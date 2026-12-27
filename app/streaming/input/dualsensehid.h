// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "SDL_compat.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#ifdef __APPLE__
#include <atomic>
#include <chrono>

// macOS lets a gamepad's Bluetooth link sleep between polls every 15 ms, or
// 7.5 ms in Game Mode. The pad then sends about 60-130 input reports/s, and
// speaker audio does not fit through. On a link that stays awake it sends
// 350-650/s. Counting input tells the two apart without extra traffic.
class BluetoothLinkMeter {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr auto window = std::chrono::milliseconds(200);
    static constexpr unsigned awakeRate = 200;
    static constexpr unsigned windowsToChange = 3;

    // Call for every input report. True when the verdict changed. That takes
    // several windows in a row: every new connection is awake for its first
    // 0.4 s, and one radio stall must not cut the sound.
    bool count(Clock::time_point now) {
        if (started == Clock::time_point{}) { started = now; return false; }
        ++reports;
        if (now - started < window) return false;
        rate = unsigned(reports / std::chrono::duration<double>(now - started).count());
        started = now;
        reports = 0;
        const int verdict = rate >= awakeRate;
        if (verdict != candidate) { candidate = verdict; windows = 0; }
        if (verdict == state || ++windows < windowsToChange) return false;
        windows = 0;
        state = verdict;
        return true;
    }
    bool awake() const { return state == 1; }
    unsigned reportsPerSecond() const { return rate; }

private:
    Clock::time_point started {};
    unsigned reports = 0, windows = 0;
    int candidate = -1;
    std::atomic<unsigned> rate {0};
    std::atomic<int> state {-1}; // Unknown counts as asleep.
};
#endif

// Output-only handle for the exact controller opened by SDL. Input and ordinary
// effects stay with SDL. Implementations must not leave asynchronous writes
// referencing the caller's buffer after write() returns.
class DualSenseHidOutput {
public:
    virtual ~DualSenseHidOutput() = default;
    virtual bool write(const uint8_t* report, size_t size) = 0;
    virtual bool supportsReport(size_t) const { return true; }
    // Initial feature negotiation must not mistake a transient drop for a
    // successfully configured device.
    virtual bool configure(const uint8_t* report, size_t size) { return write(report, size); }
#ifdef __APPLE__
    // Called before a waveform starts, on the thread that calls write().
    virtual void prepare() {}
    // False while the link cannot carry speaker audio next to haptics.
    virtual bool linkAwake() const { return true; }
#endif
};

std::unique_ptr<DualSenseHidOutput> openDualSenseBluetoothOutput(SDL_GameController* controller);
