// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef _WIN32
// Before SDL, whose headers can lower WINVER below the CM property APIs.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <devpropdef.h>
#include <cfgmgr32.h>
#include <mmreg.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <wrl/client.h>
#endif
#ifdef HAVE_DUALSENSE_ALSA
#include <alsa/asoundlib.h>
#include <filesystem>
#include <fstream>
#include <cstdio>
#endif
#include "dualsensehaptics.h"
#include <ControllerHaptics.h>
#include <ControllerSpeakerPcm.h>

// macOS gets the Bluetooth path only; its USB audio path stays compiled out.
#if (defined(__linux__) || defined(_WIN32) || defined(__APPLE__) || defined(MOONLIGHT_HAPTICS_TEST)) && SDL_VERSION_ATLEAST(2, 24, 0)
#include "dualsensehid.h"
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
#include "dualsensebtaudio.h"
#endif
#include "../../../third-party/saxense/packet.h"
#include <array>
#include <atomic>
#include <limits>
#include <algorithm>
#include <chrono>
#ifdef __APPLE__
#include <cstdlib>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <pthread.h>
#endif
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <vector>
#ifdef _WIN32
#include <future>
#endif

namespace {
using Clock = std::chrono::steady_clock;
constexpr auto staleChunk = std::chrono::milliseconds(40);
#ifdef __APPLE__
// Windows' 10 ms of speaker sound arrive as two packets at once. The first wakes
// the worker, which then holds its lock for microseconds just as the second one
// comes in. Losing that one would also throw away the sound already waiting.
void waitBriefly(std::unique_lock<std::mutex>& lock) {
    const auto giveUp = Clock::now() + std::chrono::milliseconds(1);
    while (!lock.owns_lock() && Clock::now() < giveUp) {
        std::this_thread::yield();
        (void)lock.try_lock();
    }
}
#endif
constexpr auto idleTimeout = std::chrono::milliseconds(60);
constexpr auto period = std::chrono::nanoseconds(32000000000LL / SAXENSE_RATE);
#ifdef __APPLE__
// macOS wakes ordinary threads 3-5 ms late to save power, whatever their QoS
// class. Ask for the punctual scheduling audio threads get.
void wakeOnTime() {
    mach_timebase_info_data_t base{};
    mach_timebase_info(&base);
    const auto ticks = [&](std::chrono::nanoseconds time) {
        return uint32_t(uint64_t(time.count()) * base.denom / base.numer);
    };
    thread_time_constraint_policy_data_t policy{ticks(period), ticks(std::chrono::milliseconds(1)),
                                                ticks(std::chrono::milliseconds(5)), true};
    if (thread_policy_set(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
                          reinterpret_cast<thread_policy_t>(&policy),
                          THREAD_TIME_CONSTRAINT_POLICY_COUNT) != KERN_SUCCESS)
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "DualSense waveform output runs without punctual scheduling");
}
#endif

struct Chunk {
    uint32_t sequence;
    uint16_t frames;
    Clock::time_point received;
    std::array<uint8_t, ML_HAPTICS_MAX_FRAMES * ML_HAPTICS_FRAME_BYTES> pcm;
};

struct SpeakerChunk {
  uint32_t generation;
  uint32_t sequence;
  uint64_t samplePosition;
  uint16_t frames;
  uint16_t flags;
  Clock::time_point received;
  std::array<uint8_t, ML_SPEAKER_PCM_MAX_FRAMES * ML_SPEAKER_PCM_FRAME_BYTES>
      pcm;
};

// Input side shared by every transport. Workers own conversion and pacing.
std::atomic<uint64_t> nextSpeakerOwnerToken{0};
uint64_t allocateSpeakerOwner(std::atomic<uint64_t>& counter) {
  auto previous = counter.load(std::memory_order_relaxed);
  for (;;) {
    if (previous == std::numeric_limits<uint64_t>::max()) return 0;
    if (counter.compare_exchange_weak(previous, previous + 1, std::memory_order_relaxed))
      return previous + 1;
  }
}

struct Backend {
    std::atomic<uint64_t> speakerOwnerToken{allocateSpeakerOwner(nextSpeakerOwnerToken)};
    // Dedicated device-submission gate. Never acquire it under registryMutex.
    std::mutex speakerSubmissionMutex;
    std::mutex mutex;
    std::deque<Chunk> queue;
    std::deque<SpeakerChunk> speakerQueue;
    bool stopped = false;
    bool failed = false;
    bool waveformMode = false;
    bool speakerMode = false;
    Clock::time_point lastNonzero {};
    uint32_t latestSequence = 0;
    bool haveInputSequence = false;
    uint32_t speakerGeneration = 0;
    uint32_t speakerLatestSequence = 0;
    uint64_t speakerNextSamplePosition = 0;
    bool haveSpeakerSequence = false;
    bool haveSpeakerSamplePosition = false;

    virtual ~Backend() = default;
    virtual void notify() = 0; // Called with mutex held.
    virtual bool speakerOutputReady() const { return false; }
    virtual bool dropIdleSpeakerSilence() const { return false; }

    template<class Submit>
    bool submitSpeakerFrame(uint64_t owner, Submit submit) {
        std::lock_guard<std::mutex> submission(speakerSubmissionMutex);
        // The callback performs the actual device submission while this gate
        // is held. A stale owner must render no speaker samples, but may still
        // submit independent actuator output.
        return submit(owner != 0 && owner == speakerOwnerToken.load());
    }

    void resetSpeakerOwner() {
        std::lock_guard<std::mutex> submission(speakerSubmissionMutex);
        std::lock_guard<std::mutex> guard(mutex);
        speakerOwnerToken = allocateSpeakerOwner(nextSpeakerOwnerToken);
        speakerQueue.clear();
        speakerMode = false;
        speakerGeneration = 0;
        haveSpeakerSequence = false;
        haveSpeakerSamplePosition = false;
        notify();
    }

    bool playing() {
        std::lock_guard<std::mutex> guard(mutex);
        return !failed && (waveformMode || !queue.empty());
    }

    void receive(uint32_t sequence, const uint8_t* pcm, uint16_t frames) {
        std::lock_guard<std::mutex> guard(mutex);
        if (stopped || failed) return;
        // Filter before rumble priority or idle timers are changed. Ingress
        // retains sequence across idle silence, so delayed PCM cannot restart
        // an effect the host has already ended. Unsigned subtraction wraps.
        if (haveInputSequence && int32_t(sequence - latestSequence) <= 0) return;
        latestSequence = sequence;
        haveInputSequence = true;
        const auto now = Clock::now();
        const bool nonzero = std::any_of(pcm, pcm + frames * 4u,
                                        [](uint8_t sample) { return sample != 0; });
        if (nonzero) lastNonzero = now;
        // An open USB audio endpoint can send zeros indefinitely. Once the
        // effect has drained, those packets must neither acquire rumble
        // priority nor keep writing silence over ordinary rumble commands.
        if (!nonzero && !waveformMode && queue.empty()) return;
        // Overflow discards old audio; bounded memory and bounded playout latency.
        if (queue.size() >= 8) queue.clear();
        Chunk chunk {};
        chunk.sequence = sequence; chunk.frames = frames;
        chunk.received = now;
        memcpy(chunk.pcm.data(), pcm, frames * 4);
        queue.push_back(chunk);
        notify();
    }

    void receiveSpeaker(uint64_t owner, uint32_t generation, uint32_t sequence,
                        uint64_t samplePosition, uint16_t flags,
                        const uint8_t *pcm, uint16_t frames) {
      // Dropping one bounded audio block is preferable to stalling control.
      std::unique_lock<std::mutex> guard(mutex, std::try_to_lock);
#ifdef __APPLE__
      waitBriefly(guard);
#endif
      if (!guard.owns_lock()) return;
      if (!owner || owner != speakerOwnerToken.load()) return;
      if (stopped || failed || !speakerOutputReady() || !pcm || frames == 0 ||
          frames > ML_SPEAKER_PCM_MAX_FRAMES || generation == 0 ||
          (flags & ~ML_SPEAKER_PCM_FLAG_DISCONTINUITY) != 0)
        return;

      const bool generationChanged = speakerGeneration != generation;
      if (generationChanged) {
        if (speakerGeneration != 0 &&
            int32_t(generation - speakerGeneration) <= 0)
          return;
        speakerGeneration = generation;
        speakerQueue.clear();
        haveSpeakerSequence = false;
        haveSpeakerSamplePosition = false;
      }
      if (haveSpeakerSequence && int32_t(sequence - speakerLatestSequence) <= 0)
        return;
      if (haveSpeakerSamplePosition &&
          samplePosition < speakerNextSamplePosition &&
          !(flags & ML_SPEAKER_PCM_FLAG_DISCONTINUITY))
        return;

      const bool nonzero = std::any_of(pcm, pcm + frames * ML_SPEAKER_PCM_FRAME_BYTES,
                                       [](uint8_t value) { return value != 0; });
      // Keep advancing the ingress sequence even when idle silence is dropped.
      // Otherwise an open but silent device would continuously wake the HID
      // worker and overwrite ordinary controller rumble with silent reports.
      if (!nonzero && dropIdleSpeakerSilence() && !speakerMode && speakerQueue.empty()) {
        speakerLatestSequence = sequence;
        haveSpeakerSequence = true;
        speakerNextSamplePosition = samplePosition + frames;
        haveSpeakerSamplePosition = true;
        return;
      }

      SpeakerChunk chunk{};
      chunk.generation = generation;
      chunk.sequence = sequence;
      chunk.samplePosition = samplePosition;
      chunk.frames = frames;
      chunk.flags = flags;
      chunk.received = Clock::now();
      memcpy(chunk.pcm.data(), pcm, frames * ML_SPEAKER_PCM_FRAME_BYTES);
      if (generationChanged || (flags & ML_SPEAKER_PCM_FLAG_DISCONTINUITY) ||
          (haveSpeakerSamplePosition &&
           samplePosition != speakerNextSamplePosition)) {
        // Keep the new packet but remove queued pre-gap samples. The render
        // worker also clears its local FIFO when it observes this boundary.
        speakerQueue.clear();
        chunk.flags |= ML_SPEAKER_PCM_FLAG_DISCONTINUITY;
      }
      if (speakerQueue.size() >= 8) {
        speakerQueue.clear();
        chunk.flags |= ML_SPEAKER_PCM_FLAG_DISCONTINUITY;
      }
      speakerLatestSequence = sequence;
      haveSpeakerSequence = true;
      speakerNextSamplePosition = samplePosition + frames;
      haveSpeakerSamplePosition = true;
      speakerQueue.push_back(chunk);
      notify();
    }
};

struct Playback final : Backend {
    std::unique_ptr<DualSenseHidOutput> output;
    SDL_GameController* controller = nullptr;
    SDL_AudioStream* converter = nullptr;
    std::condition_variable wake;
    std::thread worker;
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
    std::unique_ptr<DualSenseBtAudio> speaker;
    uint8_t firstReportSequence = 0;
    bool speakerOutputReady() const override { return speaker && speaker->ready(); }
    bool dropIdleSpeakerSilence() const override { return true; }
#endif
#ifdef __APPLE__
    // Unless the link stays awake, macOS gives a DualSense one small Bluetooth
    // packet every 15 ms (7.5 ms in Game Mode) and a waveform report needs two.
    // That cannot carry all 94 reports/s, so spend it only on blocks that can
    // be felt. Awake, everything is sent, as on Windows and Linux.
    static constexpr int faintPeak = 3; // of 127
    uint64_t sentBlocks = 0, faintBlocks = 0, lateBlocks = 0;
    uint64_t speakerBlocks = 0, unsentSpeakerFrames = 0, speakerGaps = 0, speakerCuts = 0, skippedSpeakerFrames = 0;
    bool motorsMoving = false;

    // Windows hands over speaker sound 10 ms at a time, and each piece can be
    // some 15 ms late behind the host's control loop and a video frame. Start
    // with 20 ms in reserve, or the first moments of every word break up.
    static constexpr size_t speakerStart = (DualSenseBtAudio::inputFrames + 960) * 2;
    // A short sound may be all there is. The host starts over, which clears it
    // here, when the next one comes more than 50 ms later: play it before that.
    static constexpr auto speakerStartWait = std::chrono::milliseconds(30);
    static constexpr size_t speakerFade = 96; // 2 ms
    static constexpr auto lateHaptics = std::chrono::milliseconds(4);

    // Keep at most the newest two whole blocks (21 ms) after a slow write.
    // Next to speaker sound, which does not wait for late vibration, keep one
    // more: the same delays would otherwise insert silence and then drop it.
    bool dropLateBlocks(bool speakerSounds) {
        uint8_t late[SAXENSE_PCM_BYTES];
        while (SDL_AudioStreamAvailable(converter) >= (speakerSounds ? 4 : 3) * SAXENSE_PCM_BYTES) {
            if (SDL_AudioStreamGet(converter, late, sizeof(late)) != sizeof(late)) return false;
            ++lateBlocks;
        }
        return true;
    }
#endif

    ~Playback() override {
        { std::lock_guard<std::mutex> lock(mutex); stopped = true; }
        wake.notify_all();
        if (worker.joinable()) worker.join();
        if (converter) SDL_FreeAudioStream(converter);
#ifdef __APPLE__
        if (sentBlocks || unsentSpeakerFrames)
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "DualSense blocks: %llu sent (%llu with speaker sound), %llu too faint to feel, %llu dropped because they came late; "
                        "speaker sound: %llu cuts because it came late, %llu gaps on the way, %llu ms skipped to catch up, %llu ms not sent because the link sleeps",
                        (unsigned long long)sentBlocks, (unsigned long long)speakerBlocks, (unsigned long long)faintBlocks,
                        (unsigned long long)lateBlocks, (unsigned long long)speakerCuts, (unsigned long long)speakerGaps,
                        (unsigned long long)skippedSpeakerFrames / 48, (unsigned long long)unsentSpeakerFrames / 48);
#endif
    }

    void notify() override { wake.notify_all(); }

    bool write(uint8_t sequence, const uint8_t* samples) {
        uint8_t report[SAXENSE_REPORT_BYTES];
        saxense_packet(report, sequence, samples);
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
        if (speaker) {
            // Speaker and haptics share one Bluetooth audio-session sequence.
            report[1] = uint8_t((sequence & 15) << 4);
            DualSenseBtAudio::checksum(report, sizeof(report));
        }
#endif
        return output->write(report, sizeof(report));
    }

    void run() {
        uint8_t sequence = 0;
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
        sequence = firstReportSequence;
        uint8_t audioSequence = firstReportSequence;
#endif
        uint32_t expected = 0;
        bool haveSequence = false;
        bool active = false;
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
        std::deque<int16_t> speakerFifo;
        uint64_t speakerOwner = speakerOwnerToken.load();
        auto speakerLastNonzero = Clock::time_point{};
        auto speakerFirstNonzero = Clock::time_point{};
        bool speakerPrimed = false;
#endif
#ifdef __APPLE__
        bool speakerFadeIn = false;
        wakeOnTime();
#endif
        auto deadline = Clock::now();
        std::unique_lock<std::mutex> lock(mutex);
        while (!stopped && !failed) {
            if (!active) {
                wake.wait(lock, [&] { return stopped || !queue.empty() || !speakerQueue.empty(); });
                if (stopped) break;
                active = true;
                deadline = Clock::now();
            }
            const auto now = Clock::now();
            if (!waveformMode && !queue.empty()) {
                // Clear SDL's remembered emulated rumble so later LED writes
                // cannot inadvertently disable waveform playback.
                lock.unlock();
                SDL_GameControllerRumble(controller, 0, 0, 0);
#ifdef __APPLE__
                output->prepare();
#endif
                lock.lock();
                waveformMode = true;
            }
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
            if (speakerOwner != speakerOwnerToken.load()) {
                speakerOwner = speakerOwnerToken.load();
                speakerFifo.clear();
                speakerLastNonzero = {};
                speakerFirstNonzero = {};
                speakerPrimed = false;
            }
#ifdef __APPLE__
            // A sleeping link cannot carry speaker reports; keep it for haptics.
            const bool linkAwake = output->linkAwake();
            if (!linkAwake) {
                for (const auto& chunk : speakerQueue)
                    if (std::any_of(chunk.pcm.begin(), chunk.pcm.begin() + chunk.frames * ML_SPEAKER_PCM_FRAME_BYTES,
                                    [](uint8_t value) { return value != 0; })) unsentSpeakerFrames += chunk.frames;
                speakerQueue.clear();
                speakerFifo.clear();
                speakerLastNonzero = {};
                speakerFirstNonzero = {};
                speakerPrimed = false;
            }
#endif
            while (!speakerQueue.empty()) {
                auto chunk = speakerQueue.front();
                speakerQueue.pop_front();
#ifdef __APPLE__
                speakerGaps += speakerPrimed && (chunk.flags & ML_SPEAKER_PCM_FLAG_DISCONTINUITY);
#endif
                if (now - chunk.received > staleChunk || (chunk.flags & ML_SPEAKER_PCM_FLAG_DISCONTINUITY)) {
                    speakerFifo.clear();
                    speakerPrimed = false;
                    speakerFirstNonzero = {};
                    speakerLastNonzero = {};
                }
                if (now - chunk.received > staleChunk) continue;
                bool nonzero = false;
                for (size_t i = 0; i < chunk.frames * 2u; ++i) {
                    const auto value = int16_t(MlSpeakerRead16(chunk.pcm.data() + i * 2));
                    speakerFifo.push_back(value);
                    nonzero |= value != 0;
                }
                if (nonzero) {
                    speakerLastNonzero = now;
                    if (speakerFirstNonzero == Clock::time_point{}) speakerFirstNonzero = now;
                }
                // Bound latency if the network producer gets ahead.
#ifdef __APPLE__
                if (speakerFifo.size() > speakerStart * 2) {
                    // After a slow write. Blend over the skipped part, without a click.
                    const size_t skipped = speakerFifo.size() - speakerStart;
                    skippedSpeakerFrames += skipped / 2;
                    for (size_t i = 0; i < speakerFade * 2; ++i) {
                        const int in = int(i / 2), out = int(speakerFade) - in;
                        speakerFifo[skipped + i] = int16_t((speakerFifo[i] * out + speakerFifo[skipped + i] * in) / int(speakerFade));
                    }
                    speakerFifo.erase(speakerFifo.begin(), speakerFifo.begin() + skipped);
                }
#else
                if (speakerFifo.size() > DualSenseBtAudio::inputFrames * 2 * 4)
                    speakerFifo.erase(speakerFifo.begin(), speakerFifo.end() - DualSenseBtAudio::inputFrames * 2);
#endif
            }
#endif
            while (!queue.empty()) {
                auto chunk = queue.front();
                queue.pop_front();
                if (now - chunk.received > std::chrono::milliseconds(40)) {
                    SDL_AudioStreamClear(converter); haveSequence = false; continue;
                }
                if (haveSequence && chunk.sequence != expected) {
                    // Drop late/duplicate packets. On loss, discard resampler
                    // history rather than replaying samples from before the gap.
                    if (int32_t(chunk.sequence - expected) < 0) continue;
                    SDL_AudioStreamClear(converter);
                }
                expected = chunk.sequence + 1; haveSequence = true;
                if (SDL_AudioStreamAvailable(converter) > 4 * SAXENSE_PCM_BYTES)
                    SDL_AudioStreamClear(converter);
                if (SDL_AudioStreamPut(converter, chunk.pcm.data(), chunk.frames * 4) < 0) {
                    failed = true; break;
                }
#ifdef __APPLE__
                if (!dropLateBlocks(speakerPrimed)) { failed = true; break; }
#endif
            }
            if (failed) break;
            if (Clock::now() < deadline) {
                wake.wait_until(lock, deadline, [&] { return stopped; });
                continue;
            }
#ifdef __APPLE__
            const bool starved = SDL_AudioStreamAvailable(converter) < SAXENSE_PCM_BYTES;
            // Speaker reports cannot wait long for vibration, but the few
            // milliseconds until its next packet beat a silent block.
            if (starved && speakerPrimed && now - lastNonzero <= idleTimeout && now < deadline + lateHaptics) {
                wake.wait_until(lock, deadline + lateHaptics, [&] { return stopped || !queue.empty(); });
                continue;
            }
#endif
            uint8_t samples[SAXENSE_PCM_BYTES] {};
            if (SDL_AudioStreamAvailable(converter) >= SAXENSE_PCM_BYTES &&
                SDL_AudioStreamGet(converter, samples, sizeof(samples)) != sizeof(samples)) {
                failed = true; break;
            }
            const bool hapticsIdle = now - lastNonzero > std::chrono::milliseconds(60);
            const bool includeHaptics = !hapticsIdle || waveformMode;
            if (hapticsIdle) {
                SDL_AudioStreamClear(converter);
                memset(samples, 0, sizeof(samples));
                waveformMode = false; haveSequence = false;
            }
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
            const bool speakerPending = speaker && speakerLastNonzero != Clock::time_point{} &&
                now - speakerLastNonzero <= std::chrono::milliseconds(80);
#ifdef __APPLE__
            if (speakerPending && !speakerPrimed &&
                (speakerFifo.size() >= speakerStart ||
                 (!speakerFifo.empty() && speakerFirstNonzero != Clock::time_point{} &&
                  now - speakerFirstNonzero >= speakerStartWait))) speakerPrimed = true;
#else
            if (speakerPending && !speakerPrimed &&
                (speakerFifo.size() >= DualSenseBtAudio::inputFrames * 2 ||
                 now - speakerFirstNonzero >= std::chrono::milliseconds(20))) speakerPrimed = true;
#endif
            const bool speakerActive = speakerPending && speakerPrimed;
            // Prebuffered samples also need discontinuity packets, including
            // silent ones, so the worker can discard obsolete audio promptly.
            speakerMode = speakerPending;
            std::array<int16_t, DualSenseBtAudio::inputFrames * 2> speakerSamples{};
            if (speakerActive) {
#ifdef __APPLE__
                const size_t ready = std::min(speakerFifo.size(), speakerSamples.size());
#endif
                for (auto &sample : speakerSamples) {
                    if (speakerFifo.empty()) break;
                    sample = speakerFifo.front();
                    speakerFifo.pop_front();
                }
#ifdef __APPLE__
                if (speakerFadeIn) {
                    ++speakerCuts;
                    for (size_t i = 0; i < speakerFade * 2; ++i)
                        speakerSamples[i] = int16_t(speakerSamples[i] * int(i / 2) / int(speakerFade));
                }
                speakerFadeIn = false;
                if (ready < speakerSamples.size()) {
                    // The rest is late. Fade out and fill the reserve again: one
                    // short pause instead of a click in every block.
                    for (size_t i = 0; i < std::min(ready, speakerFade * 2); ++i)
                        speakerSamples[ready - 1 - i] = int16_t(speakerSamples[ready - 1 - i] * int(i / 2) / int(speakerFade));
                    speakerPrimed = false;
                    speakerFirstNonzero = {}; // Wait from when sound returns.
                    speakerFadeIn = true;
                }
#endif
            } else if (!speakerPending) {
                speakerFifo.clear();
                speakerPrimed = false;
                speakerFirstNonzero = {};
#ifdef __APPLE__
                speakerFadeIn = false;
#endif
            }
            active = !hapticsIdle || speakerPending;
            const auto outputOwner = speakerOwner;
#else
            active = !hapticsIdle;
#endif
#ifdef __APPLE__
            if (!hapticsIdle) {
                if (starved && !speakerActive) {
                    // Between two network packets there is nothing to play yet.
                    // Wait instead of cutting the effect with silence. Speaker
                    // reports have their own clock and do not wait.
                    wake.wait_until(lock, speakerPending ? now + std::chrono::milliseconds(5)
                                                         : lastNonzero + idleTimeout + std::chrono::milliseconds(1),
                                    [&] { return stopped || !queue.empty() || !speakerQueue.empty(); });
                    continue;
                }
                const bool faint = std::all_of(samples, samples + sizeof(samples), [](uint8_t sample) {
                    return std::abs(int(int8_t(sample))) <= faintPeak;
                });
                if (faint && !linkAwake) {
                    if (!motorsMoving) { ++faintBlocks; continue; }
                    // One silent block ends an effect; the idle block repeats it.
                    memset(samples, 0, sizeof(samples));
                }
                motorsMoving = !faint;
            } else motorsMoving = false;
            sentBlocks += includeHaptics || speakerActive;
            speakerBlocks += speakerActive;
#endif
            lock.unlock();
            bool success = true;
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
            if (speakerActive) {
                success = submitSpeakerFrame(outputOwner, [&](bool validOwner) {
                    if (!validOwner) return !includeHaptics || write(sequence++, samples);
                    std::array<uint8_t, DualSenseBtAudio::reportBytes> report{};
                    return speaker->make(sequence++, audioSequence++, speakerSamples.data(),
                                         samples, report, includeHaptics) &&
                           output->write(report.data(), report.size());
                });
            } else
#endif
            if (includeHaptics) {
                success = write(sequence++, samples);
            }
            lock.lock();
            failed = !success;
            if (!active) waveformMode = false;
            // Do not burst old samples after a scheduler stall.
            deadline = std::max(deadline + period, Clock::now());
        }
        queue.clear();
        speakerQueue.clear();
        const bool stopWaveform = waveformMode && !failed;
        waveformMode = false;
        lock.unlock();
        uint8_t silence[SAXENSE_PCM_BYTES] {};
        if (stopWaveform) write(sequence++, silence);
        if (failed) SDL_LogWarn(SDL_LOG_CATEGORY_INPUT, "DualSense waveform output failed; reconnect the controller to retry");
        // std::thread does not run SDL_CreateThread's TLS cleanup wrapper.
        SDL_TLSCleanup();
    }
};

#if defined(_WIN32) || defined(HAVE_DUALSENSE_ALSA)
// Both native USB renderers submit the same four channels in USB order.
struct UsbPlayback : Backend {
    SDL_GameController* controller = nullptr;
    std::thread worker;

    bool speakerOutputReady() const override { return true; }
    bool dropIdleSpeakerSilence() const override { return true; }
    virtual long availableFrames() = 0;
    virtual long renderFrames(const float* samples, size_t frames) = 0;
    virtual bool waitForDevice(bool active) = 0;

    void stop() {
        { std::lock_guard<std::mutex> lock(mutex); stopped = true; }
        notify();
        if (worker.joinable()) worker.join();
    }

    void play(size_t bufferFrames) {
        constexpr size_t prebufferFrames = 480;   // 10 ms absorbs packet jitter.
        constexpr size_t maxFrames = 48 * 40;     // Bound queued playout latency.
        constexpr auto prebufferTimeout = std::chrono::milliseconds(10);
        std::vector<int16_t> actuatorFifo;
        std::vector<int16_t> speakerFifo;
        actuatorFifo.reserve((maxFrames + ML_HAPTICS_MAX_FRAMES) * 2);
        speakerFifo.reserve((maxFrames + ML_SPEAKER_PCM_MAX_FRAMES) * 2);
        std::vector<int16_t> actuatorFrame(bufferFrames * 2);
        std::vector<int16_t> speakerFrame(bufferFrames * 2);
        std::vector<float> outputFrame(bufferFrames * 4);
        uint32_t expected = 0;
        bool haveSequence = false;
        bool active = false;
        bool started = false;
        auto startBy = Clock::now();
        uint64_t renderedSpeakerOwner = 0;
        uint32_t speakerGeneration = 0;
        uint64_t speakerExpectedPosition = 0;
        bool haveSpeakerPosition = false;
        bool speakerActive = false;
        bool speakerStarted = false;
        auto speakerStartBy = Clock::now();
        auto speakerLastPacket = Clock::time_point{};
        std::unique_lock<std::mutex> lock(mutex);
        while (!stopped && !failed) {
            // Reconnect can rotate a retained endpoint without recreating this
            // worker. Discard its private FIFO at the next synchronized turn.
            if (renderedSpeakerOwner != speakerOwnerToken) {
              renderedSpeakerOwner = speakerOwnerToken;
              speakerFifo.clear();
              speakerGeneration = 0;
              haveSpeakerPosition = false;
              speakerActive = speakerStarted = false;
              speakerLastPacket = {};
            }
            if (!active && !queue.empty()) {
                // Clear SDL's remembered emulated rumble, as on Bluetooth.
                lock.unlock();
                SDL_GameControllerRumble(controller, 0, 0, 0);
                lock.lock();
                active = true; started = false;
                waveformMode = true;
                startBy = Clock::now() + prebufferTimeout;
            }
            if (!speakerActive && !speakerQueue.empty()) {
              speakerActive = true;
              speakerStarted = false;
              speakerStartBy = Clock::now() + prebufferTimeout;
            }
            const auto now = Clock::now();
            while (!queue.empty()) {
                const Chunk& chunk = queue.front();
                const bool stale = now - chunk.received > staleChunk;
                // Drop late/duplicate packets and discard buffered samples across
                // a discontinuity rather than replaying pre-loss feedback.
                const bool late = haveSequence && int32_t(chunk.sequence - expected) < 0;
                if (stale || (!late && haveSequence && chunk.sequence != expected)) {
                  actuatorFifo.clear();
                  haveSequence = false;
                }
                if (!stale && !late) {
                    expected = chunk.sequence + 1; haveSequence = true;
                    for (unsigned i = 0; i < chunk.frames * 2u; ++i)
                      actuatorFifo.push_back(
                          int16_t(MlHapticsRead16(chunk.pcm.data() + i * 2)));
                }
                queue.pop_front();
            }
            while (!speakerQueue.empty()) {
              const SpeakerChunk &chunk = speakerQueue.front();
              const bool stale = now - chunk.received > staleChunk;
              if (chunk.generation != speakerGeneration) {
                speakerFifo.clear();
                speakerGeneration = chunk.generation;
                haveSpeakerPosition = false;
              }
              const bool discontinuity =
                  (chunk.flags & ML_SPEAKER_PCM_FLAG_DISCONTINUITY) != 0;
              if (stale || discontinuity ||
                  (haveSpeakerPosition &&
                   chunk.samplePosition != speakerExpectedPosition)) {
                speakerFifo.clear();
                haveSpeakerPosition = false;
              }
              if (!stale) {
                speakerExpectedPosition = chunk.samplePosition + chunk.frames;
                haveSpeakerPosition = true;
                for (unsigned i = 0; i < chunk.frames * 2u; ++i)
                  speakerFifo.push_back(
                      int16_t(MlSpeakerRead16(chunk.pcm.data() + i * 2)));
                speakerLastPacket = chunk.received;
                speakerActive = true;
              }
              speakerQueue.pop_front();
            }
            if (actuatorFifo.size() > maxFrames * 2)
              actuatorFifo.erase(actuatorFifo.begin(),
                                 actuatorFifo.end() - prebufferFrames * 2);
            if (speakerFifo.size() > maxFrames * 2)
              speakerFifo.erase(speakerFifo.begin(),
                                speakerFifo.end() - prebufferFrames * 2);
            if (active && now - lastNonzero > idleTimeout) {
                // Already-submitted samples drain; afterwards the engine renders silence.
                actuatorFifo.clear();
                active = false; started = false; haveSequence = false;
                waveformMode = false;
            }
            if (speakerActive && speakerLastPacket != Clock::time_point{} &&
                now - speakerLastPacket > idleTimeout) {
              speakerFifo.clear();
              speakerActive = false;
              speakerStarted = false;
              haveSpeakerPosition = false;
            }
            speakerMode = speakerActive;
            lock.unlock();

            if (active && !started &&
                (actuatorFifo.size() >= prebufferFrames * 2 || now >= startBy))
              started = true;
            if (speakerActive && !speakerStarted &&
                (speakerFifo.size() >= prebufferFrames * 2 ||
                 now >= speakerStartBy))
              speakerStarted = true;
            const bool success = submitSpeakerFrame(renderedSpeakerOwner, [&](bool ownerMatches) {
              if (!ownerMatches) {
                speakerFifo.clear();
                speakerActive = speakerStarted = false;
                haveSpeakerPosition = false;
              }
              if ((started && !actuatorFifo.empty()) ||
                  (speakerStarted && !speakerFifo.empty())) {
                const auto available = availableFrames();
                if (available < 0) return false;
                const size_t readyFrames = std::max(
                    started ? actuatorFifo.size() / 2 : 0,
                    speakerStarted ? speakerFifo.size() / 2 : 0);
                const size_t frames = std::min({size_t(available), bufferFrames, readyFrames});
                if (frames) {
                    const size_t samples = frames * 2;
                    const size_t speakerSamples = speakerStarted ? std::min(samples, speakerFifo.size()) : 0;
                    const size_t actuatorSamples = started ? std::min(samples, actuatorFifo.size()) : 0;
                    std::fill_n(speakerFrame.begin(), samples, int16_t{});
                    std::fill_n(actuatorFrame.begin(), samples, int16_t{});
                    std::copy_n(speakerFifo.begin(), speakerSamples, speakerFrame.begin());
                    std::copy_n(actuatorFifo.begin(), actuatorSamples, actuatorFrame.begin());
                    MlSpeakerPcmRouteFourChannel(speakerFrame.data(), actuatorFrame.data(),
                                                outputFrame.data(), frames);
                    const auto submitted = renderFrames(outputFrame.data(), frames);
                    if (submitted < 0 || size_t(submitted) > frames) return false;
                    speakerFifo.erase(speakerFifo.begin(), speakerFifo.begin() +
                                      std::min(speakerSamples, size_t(submitted) * 2));
                    actuatorFifo.erase(actuatorFifo.begin(), actuatorFifo.begin() +
                                        std::min(actuatorSamples, size_t(submitted) * 2));
                }
              }
              return true;
            });
            // While active, also wake for engine periods and idle/prebuffer
            // deadlines. Idle workers sleep until a packet or stop request.
            const bool ready = success && waitForDevice(active || speakerActive);
            lock.lock();
            failed = !ready;
        }
        queue.clear();
        speakerQueue.clear();
        waveformMode = false;
        lock.unlock();
        if (failed) SDL_LogWarn(SDL_LOG_CATEGORY_INPUT, "DualSense waveform output failed; reconnect the controller to retry");
    }
};
#endif

#ifdef _WIN32
using Microsoft::WRL::ComPtr;

// Defined locally so this translation unit needs no INITGUID instantiation.
const DEVPROPKEY deviceInstanceIdKey =
    {{0x78c34fc8, 0x104a, 0x4aca, {0x9e, 0xa4, 0x52, 0x4d, 0x52, 0x99, 0x6e, 0x57}}, 256};
const DEVPROPKEY deviceContainerIdKey =
    {{0x8c7ed206, 0x3f8a, 0x4827, {0xb3, 0xab, 0xae, 0x9e, 0x1f, 0xae, 0xfc, 0x6c}}, 2};
const PROPERTYKEY endpointContainerIdKey =
    {{0x8c7ed206, 0x3f8a, 0x4827, {0xb3, 0xab, 0xae, 0x9e, 0x1f, 0xae, 0xfc, 0x6c}}, 2};
const GUID noContainer = {0x00000000, 0x0000, 0x0000, {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff}};
const GUID pcmSubtype = {0x00000001, 0x0000, 0x0010, {0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71}};
const GUID floatSubtype = {0x00000003, 0x0000, 0x0010, {0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71}};

// The HID interface and the USB audio function share one device container.
bool containerForInterface(const char* path, GUID& container) {
    const int chars = MultiByteToWideChar(CP_UTF8, 0, path, -1, nullptr, 0);
    if (chars <= 0) return false;
    std::wstring interfacePath(chars, L'\0');
    if (MultiByteToWideChar(CP_UTF8, 0, path, -1, &interfacePath[0], chars) != chars) return false;
    DEVPROPTYPE type = DEVPROP_TYPE_EMPTY;
    WCHAR instance[MAX_DEVICE_ID_LEN] {};
    ULONG size = sizeof(instance);
    if (CM_Get_Device_Interface_PropertyW(interfacePath.c_str(), &deviceInstanceIdKey, &type,
                                          reinterpret_cast<PBYTE>(instance), &size, 0) != CR_SUCCESS ||
        type != DEVPROP_TYPE_STRING) return false;
    DEVINST node = 0;
    if (CM_Locate_DevNodeW(&node, instance, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS) return false;
    size = sizeof(container);
    return CM_Get_DevNode_PropertyW(node, &deviceContainerIdKey, &type,
                                    reinterpret_cast<PBYTE>(&container), &size, 0) == CR_SUCCESS &&
        type == DEVPROP_TYPE_GUID && !IsEqualGUID(container, noContainer);
}

// USB: Windows exposes the actuators as channels 3/4 of the controller's
// four-channel render endpoint, the same path native PC games use.
struct WasapiPlayback final : UsbPlayback {
    GUID container {};
    HANDLE dataEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    HANDLE audioEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    ComPtr<IAudioClient> client;
    ComPtr<IAudioRenderClient> render;
    UINT32 bufferFrames = 0;
    bool exclusive = false;

    ~WasapiPlayback() override {
        stop();
        if (audioEvent) CloseHandle(audioEvent);
        if (dataEvent) CloseHandle(dataEvent);
    }

    void notify() override { if (dataEvent) SetEvent(dataEvent); }

    long availableFrames() override {
        UINT32 padding = 0;
        if (FAILED(client->GetCurrentPadding(&padding)) || padding > bufferFrames) return -1;
        return bufferFrames - padding;
    }

    long renderFrames(const float* samples, size_t frames) override {
        BYTE* buffer = nullptr;
        if (FAILED(render->GetBuffer(UINT32(frames), &buffer))) return -1;
        if (exclusive) {
            auto* output = reinterpret_cast<int16_t*>(buffer);
            for (size_t i = 0; i < frames * 4; ++i)
                output[i] = int16_t(samples[i] * 32768.0f);
        } else {
            memcpy(buffer, samples, frames * 4 * sizeof(float));
        }
        return SUCCEEDED(render->ReleaseBuffer(UINT32(frames), 0)) ? long(frames) : -1;
    }

    bool waitForDevice(bool active) override {
        const HANDLE events[] = {dataEvent, audioEvent};
        const DWORD wait = active ? 5 : INFINITE;
        return WaitForMultipleObjects(active && !exclusive ? 2 : 1, events, FALSE, wait) != WAIT_FAILED;
    }

    bool open() {
        ComPtr<IMMDeviceEnumerator> enumerator;
        ComPtr<IMMDeviceCollection> endpoints;
        UINT count = 0;
        if (FAILED(CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS(&enumerator))) ||
            FAILED(enumerator->EnumAudioEndpoints(eRender, DEVICE_STATE_ACTIVE, &endpoints)) ||
            FAILED(endpoints->GetCount(&count))) return false;
        ComPtr<IMMDevice> device;
        for (UINT i = 0; i < count && !device; ++i) {
            ComPtr<IMMDevice> candidate;
            ComPtr<IPropertyStore> properties;
            if (FAILED(endpoints->Item(i, &candidate)) ||
                FAILED(candidate->OpenPropertyStore(STGM_READ, &properties))) continue;
            PROPVARIANT value;
            PropVariantInit(&value);
            if (SUCCEEDED(properties->GetValue(endpointContainerIdKey, &value)) &&
                value.vt == VT_CLSID && value.puuid && IsEqualGUID(*value.puuid, container)) device = candidate;
            PropVariantClear(&value);
        }
        if (!device) return false; // Bluetooth or audio function disabled.

        if (FAILED(device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr,
                                    reinterpret_cast<void**>(client.GetAddressOf())))) return false;
        if (!openShared()) {
            // Windows can expose a stereo shared mix for a four-channel USB
            // device. Use its native USB format when exclusive access is
            // permitted so the engine cannot fold actuator data into audio.
            client.Reset();
            if (FAILED(device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr,
                                        reinterpret_cast<void**>(client.GetAddressOf()))) ||
                !openExclusive()) {
                SDL_LogWarn(SDL_LOG_CATEGORY_INPUT,
                            "DualSense needs a four-channel shared mix or exclusive USB audio access");
                return false;
            }
        }
        return SUCCEEDED(client->GetBufferSize(&bufferFrames)) &&
               SUCCEEDED(client->GetService(IID_PPV_ARGS(&render)));
    }

    bool openShared() {
        WAVEFORMATEX* mix = nullptr;
        if (FAILED(client->GetMixFormat(&mix))) return false;
        const WORD channels = mix->nChannels;
        const DWORD mask = mix->wFormatTag == WAVE_FORMAT_EXTENSIBLE ?
            reinterpret_cast<WAVEFORMATEXTENSIBLE*>(mix)->dwChannelMask : 0;
        CoTaskMemFree(mix);
        if (channels != 4) return false;

        WAVEFORMATEXTENSIBLE format = usbFormat(32, mask, floatSubtype);
        return SUCCEEDED(client->Initialize(AUDCLNT_SHAREMODE_SHARED,
                                            AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                                                AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM |
                                                AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY,
                                            20 * 10000, 0, &format.Format, nullptr)) &&
            SUCCEEDED(client->SetEventHandle(audioEvent));
    }

    bool openExclusive() {
        constexpr DWORD quad = SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT | SPEAKER_BACK_LEFT | SPEAKER_BACK_RIGHT;
        WAVEFORMATEXTENSIBLE format = usbFormat(16, quad, pcmSubtype);
        if (client->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &format.Format, nullptr) != S_OK) {
            format.Format.wFormatTag = WAVE_FORMAT_PCM;
            format.Format.cbSize = 0;
            if (client->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &format.Format, nullptr) != S_OK)
                return false;
        }
        exclusive = SUCCEEDED(client->Initialize(AUDCLNT_SHAREMODE_EXCLUSIVE, 0, 20 * 10000, 0,
                                                 &format.Format, nullptr));
        return exclusive;
    }

    static WAVEFORMATEXTENSIBLE usbFormat(WORD bits, DWORD mask, const GUID& subtype) {
        WAVEFORMATEXTENSIBLE format {};
        format.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
        format.Format.nChannels = 4;
        format.Format.nSamplesPerSec = 48000;
        format.Format.wBitsPerSample = bits;
        format.Format.nBlockAlign = 4 * (bits / 8);
        format.Format.nAvgBytesPerSec = 48000 * format.Format.nBlockAlign;
        format.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
        format.Samples.wValidBitsPerSample = bits;
        format.dwChannelMask = mask;
        format.SubFormat = subtype;
        return format;
    }

    void run(std::promise<bool>& ready) {
        const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        const bool opened = SUCCEEDED(com) && audioEvent && dataEvent &&
            open() && SUCCEEDED(client->Start());
        ready.set_value(opened);
        if (opened) {
            if (exclusive) SDL_LogInfo(SDL_LOG_CATEGORY_INPUT, "DualSense USB audio using native four-channel WASAPI exclusive mode");
            play(bufferFrames);
            client->Stop();
        }
        render.Reset();
        client.Reset();
        if (SUCCEEDED(com)) CoUninitialize();
        SDL_TLSCleanup();
    }

};
#endif

#ifdef HAVE_DUALSENSE_ALSA
namespace fs = std::filesystem;

fs::path usbDevice(const fs::path& sysfsEntry) {
    std::error_code error;
    auto path = fs::canonical(sysfsEntry, error);
    while (!path.empty() && path != path.root_path()) {
        if (fs::exists(path / "idVendor", error) && fs::exists(path / "idProduct", error))
            return path;
        path = path.parent_path();
    }
    return {};
}

struct AlsaPlayback final : UsbPlayback {
    snd_pcm_t* pcm = nullptr;
    std::mutex eventMutex;
    std::condition_variable event;
    bool signaled = false;

    ~AlsaPlayback() override {
        stop();
        if (pcm) snd_pcm_close(pcm);
    }

    void notify() override {
        { std::lock_guard<std::mutex> lock(eventMutex); signaled = true; }
        event.notify_one();
    }

    bool waitForDevice(bool active) override {
        std::unique_lock<std::mutex> lock(eventMutex);
        if (active)
            event.wait_for(lock, std::chrono::milliseconds(5), [&] { return signaled; });
        else
            event.wait(lock, [&] { return signaled; });
        signaled = false;
        return true;
    }

    long recover(long result) {
        if (result == -EAGAIN || result == -EINTR) return 0;
        // A short effect can drain completely before the next one begins.
        if (result == -EPIPE && snd_pcm_prepare(pcm) == 0) return 0;
        return result;
    }

    long availableFrames() override {
        return recover(snd_pcm_avail_update(pcm));
    }

    long renderFrames(const float* samples, size_t frames) override {
        std::array<int16_t, ML_SPEAKER_PCM_MAX_FRAMES * 4> output;
        for (size_t i = 0; i < frames * 4; ++i)
            output[i] = int16_t(samples[i] * 32768.0f);
        return recover(snd_pcm_writei(pcm, output.data(), frames));
    }
};

std::shared_ptr<Backend> openAlsaUsb(SDL_GameController* controller, const char* sdlPath,
                                    const fs::path& sysClass = "/sys/class") {
    const fs::path device(sdlPath);
    const auto node = device.filename();
    fs::path hid;
    if (device.parent_path() == "/dev" && node.string().rfind("hidraw", 0) == 0)
        hid = sysClass / "hidraw" / node;
    else if (device.parent_path() == "/dev/input" && node.string().rfind("event", 0) == 0)
        hid = sysClass / "input" / node;
    else
        return nullptr;
    const auto parent = usbDevice(hid);
    if (parent.empty()) return nullptr;
    // A Bluetooth receiver can itself be on USB. Require the controller's own
    // Sony USB identity on this exact parent before matching any audio device.
    unsigned vendor = 0, product = 0;
    std::ifstream(parent / "idVendor") >> std::hex >> vendor;
    std::ifstream(parent / "idProduct") >> std::hex >> product;
    if (vendor != 0x054c || product != SDL_GameControllerGetProduct(controller)) return nullptr;

    auto playback = std::make_shared<AlsaPlayback>();
    std::error_code error;
    for (fs::directory_iterator entries(sysClass / "sound", error), end; !error && entries != end; entries.increment(error)) {
        const auto name = entries->path().filename().string();
        unsigned card, pcmDevice;
        int consumed = 0;
        if (std::sscanf(name.c_str(), "pcmC%uD%up%n", &card, &pcmDevice, &consumed) != 2 ||
            size_t(consumed) != name.size() || usbDevice(entries->path()) != parent)
            continue;
        const auto alsaName = "hw:" + std::to_string(card) + "," + std::to_string(pcmDevice);
        if (snd_pcm_open(&playback->pcm, alsaName.c_str(), SND_PCM_STREAM_PLAYBACK, SND_PCM_NONBLOCK) < 0)
            continue;
        if (snd_pcm_set_params(playback->pcm, SND_PCM_FORMAT_S16, SND_PCM_ACCESS_RW_INTERLEAVED,
                               4, 48000, 0, 20000) == 0) {
            // Tell ALSA to start with the first block. Short effects may never
            // fill the entire device buffer.
            snd_pcm_sw_params_t* sw;
            snd_pcm_sw_params_alloca(&sw);
            if (snd_pcm_sw_params_current(playback->pcm, sw) == 0 &&
                snd_pcm_sw_params_set_start_threshold(playback->pcm, sw, 1) == 0 &&
                snd_pcm_sw_params(playback->pcm, sw) == 0) {
                playback->controller = controller;
                playback->worker = std::thread([p = playback.get()] { p->play(ML_SPEAKER_PCM_MAX_FRAMES); SDL_TLSCleanup(); });
                return playback;
            }
        }
        snd_pcm_close(playback->pcm);
        playback->pcm = nullptr;
    }
    SDL_LogWarn(SDL_LOG_CATEGORY_INPUT, "Cannot open the DualSense's four-channel USB audio endpoint (ALSA)");
    return nullptr;
}
#endif

std::mutex registryMutex;
std::array<std::shared_ptr<Backend>, 16> registry;
std::array<uint32_t, 16> speakerGenerationFloor{};
std::array<std::weak_ptr<Backend>, 16> speakerGenerationOwner{};
#ifdef _WIN32
std::shared_ptr<Backend> openUsb(SDL_GameController* controller, const char* path) {
    auto playback = std::make_shared<WasapiPlayback>();
    if (!playback->dataEvent || !playback->audioEvent || !containerForInterface(path, playback->container)) return nullptr;
    playback->controller = controller;
    std::promise<bool> ready;
    auto opened = ready.get_future();
    playback->worker = std::thread([p = playback.get(), ready = std::move(ready)]() mutable { p->run(ready); });
    if (!opened.get()) return nullptr; // Destructor joins the finished worker.
    return playback;
}
#endif
}

bool DualSenseHaptics::attach(unsigned slot, SDL_GameController* controller) {
    if (slot >= registry.size()) return false;
#if defined(_WIN32) || defined(HAVE_DUALSENSE_ALSA)
    if (controller && SDL_GameControllerGetVendor(controller) == 0x054c &&
        (SDL_GameControllerGetProduct(controller) == 0x0ce6 ||
         SDL_GameControllerGetProduct(controller) == 0x0df2)) {
        const char* path = SDL_GameControllerPath(controller);
        const SDL_JoystickGUID guid = SDL_JoystickGetGUID(SDL_GameControllerGetJoystick(controller));
        if (path && (guid.data[0] | guid.data[1] << 8) == 0x0003) { // SDL_HARDWARE_BUS_USB
            {
                std::lock_guard<std::mutex> lock(registryMutex);
                if (registry[slot]) return false;
            }
#ifdef _WIN32
            auto usb = openUsb(controller, path);
            const char* api = "WASAPI";
#else
            auto usb = openAlsaUsb(controller, path);
            const char* api = "ALSA";
#endif
            if (!usb) {
                SDL_LogWarn(SDL_LOG_CATEGORY_INPUT, "DualSense USB speaker and waveform output unavailable for slot %u (%s)", slot, api);
                return false;
            }
            std::lock_guard<std::mutex> lock(registryMutex);
            if (registry[slot]) return false;
            registry[slot] = std::move(usb);
            SDL_LogInfo(SDL_LOG_CATEGORY_INPUT,
                        "DualSense USB speaker and waveform output ready for slot %u (%s)", slot, api);
            return true;
        }
    }
#endif
    auto playback = std::make_shared<Playback>();
    playback->output = openDualSenseBluetoothOutput(controller);
    if (!playback->output) return false;
    playback->converter = SDL_NewAudioStream(AUDIO_S16LSB, 2, 48000, AUDIO_S8, 2, SAXENSE_RATE);
    if (!playback->converter) return false;
#if defined(__linux__) || defined(_WIN32) || defined(__APPLE__)
    auto speaker = std::make_unique<DualSenseBtAudio>();
    if (speaker->ready() && playback->output->supportsReport(DualSenseBtAudio::reportBytes)) {
        // Probe the full speaker report with a silent frame. Some HID
        // stacks allow haptic reports but reject the larger audio report.
        const std::array<int16_t, DualSenseBtAudio::inputFrames * 2> silence{};
        std::array<uint8_t, DualSenseBtAudio::reportBytes> report{};
        if (speaker->make(0, 0, silence.data(), nullptr, report, false) &&
            playback->output->configure(report.data(), report.size())) {
            playback->speaker = std::move(speaker);
            playback->firstReportSequence = 1;
        }
    }
#endif
    playback->controller = controller;
    std::lock_guard<std::mutex> lock(registryMutex);
    if (registry[slot]) return false; // Single-controller merging is ambiguous.
    if (playback->speakerOutputReady())
        SDL_LogInfo(SDL_LOG_CATEGORY_INPUT, "DualSense Bluetooth speaker output ready for slot %u", slot);
    playback->worker = std::thread([p = playback.get()] { p->run(); });
    registry[slot] = std::move(playback);
    SDL_LogInfo(SDL_LOG_CATEGORY_INPUT, "DualSense Bluetooth waveform backend ready for slot %u (SAxense)", slot);
    return true;
}

void DualSenseHaptics::detach(unsigned slot) {
    std::shared_ptr<Backend> retired;
    {
        std::lock_guard<std::mutex> lock(registryMutex);
        if (slot < registry.size()) retired = std::move(registry[slot]);
    }
    // Join before the SDL controller is closed. receive() never retains owners.
}

bool DualSenseHaptics::playing(unsigned slot) {
    std::lock_guard<std::mutex> lock(registryMutex);
    if (slot >= registry.size() || !registry[slot]) return false;
    return registry[slot]->playing();
}

uint64_t DualSenseHaptics::speakerOwner(unsigned slot) {
  std::lock_guard<std::mutex> lock(registryMutex);
  if (slot >= registry.size() || !registry[slot]) return 0;
  return registry[slot]->speakerOwnerToken;
}

bool DualSenseHaptics::speakerReady(unsigned slot) {
  std::lock_guard<std::mutex> lock(registryMutex);
  if (slot >= registry.size() || !registry[slot])
    return false;
  const auto& playback = registry[slot];
  std::lock_guard<std::mutex> playbackLock(playback->mutex);
  return !playback->stopped && !playback->failed && playback->speakerOutputReady();
}

void DualSenseHaptics::resetSpeakerGenerationFloor() {
  std::array<std::shared_ptr<Backend>, 16> retained;
  {
    std::lock_guard<std::mutex> lock(registryMutex);
    retained = registry;
  }
  // Waiting for in-flight device I/O must not hold the global registry lock.
  // Each retained owner survives this wait through its shared_ptr snapshot.
  for (auto &backend : retained) {
    if (backend) backend->resetSpeakerOwner();
  }
  // Clear admission floors only after rotations. Packets arriving during the
  // reset cannot leave an old-generation floor behind for the new owner.
  std::lock_guard<std::mutex> lock(registryMutex);
  speakerGenerationFloor.fill(0);
  speakerGenerationOwner.fill({});
}

void DualSenseHaptics::receive(uint16_t slot, uint32_t sequence, const uint8_t* pcm, uint16_t frames) {
    if (!pcm || frames == 0 || frames > ML_HAPTICS_MAX_FRAMES) return;
    std::lock_guard<std::mutex> lock(registryMutex);
    if (slot >= registry.size() || !registry[slot]) return;
    registry[slot]->receive(sequence, pcm, frames);
}

void DualSenseHaptics::receiveSpeaker(uint16_t slot, uint64_t owner, uint32_t generation,
                                      uint32_t sequence,
                                      uint64_t samplePosition, uint16_t flags,
                                      const uint8_t *pcm, uint16_t frames) {
  if (!pcm || frames == 0 || frames > ML_SPEAKER_PCM_MAX_FRAMES)
    return;
  std::unique_lock<std::mutex> lock(registryMutex, std::try_to_lock);
#ifdef __APPLE__
  waitBriefly(lock);
#endif
  if (!lock.owns_lock()) return;
  if (slot >= registry.size() || !registry[slot])
    return;
  if (!owner || registry[slot]->speakerOwnerToken != owner) return;
  auto &floor = speakerGenerationFloor[slot];
  if (speakerGenerationOwner[slot].lock() != registry[slot]) floor = 0;
  if (floor != 0) {
    if (int32_t(generation - floor) < 0)
      return;
    if (generation == floor &&
        speakerGenerationOwner[slot].lock() != registry[slot])
      return;
  }
  floor = generation;
  speakerGenerationOwner[slot] = registry[slot];
  registry[slot]->receiveSpeaker(owner, generation, sequence, samplePosition, flags,
                                 pcm, frames);
}
#else
bool DualSenseHaptics::attach(unsigned, SDL_GameController*) { return false; }
void DualSenseHaptics::detach(unsigned) {}
bool DualSenseHaptics::playing(unsigned) { return false; }
void DualSenseHaptics::receive(uint16_t, uint32_t, const uint8_t*, uint16_t) {}
bool DualSenseHaptics::speakerReady(unsigned) { return false; }
void DualSenseHaptics::resetSpeakerGenerationFloor() {}
uint64_t DualSenseHaptics::speakerOwner(unsigned) { return 0; }
void DualSenseHaptics::receiveSpeaker(uint16_t, uint64_t, uint32_t, uint32_t, uint64_t,
                                      uint16_t, const uint8_t *, uint16_t) {}
#endif
