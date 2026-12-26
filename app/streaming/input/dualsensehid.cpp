// SPDX-License-Identifier: GPL-3.0-or-later
#if defined(_WIN32)
// Include before SDL, whose Windows headers can lower the API target and
// hide CancelIoEx when this transport is compiled as its own translation unit.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include "dualsensehid.h"
#include "../../../third-party/saxense/packet.h"
#include <algorithm>

#if defined(_WIN32)
extern "C" {
#include <hidsdi.h>
}
#include <vector>
#elif defined(__linux__)
#include <linux/hidraw.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#elif defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <dispatch/dispatch.h>
#include <vector>
#endif

namespace {
#if defined(_WIN32)
class WindowsHidOutput final : public DualSenseHidOutput {
public:
    HANDLE device = INVALID_HANDLE_VALUE;
    HANDLE completed = nullptr;
    std::vector<uint8_t> buffer;

    bool supportsReport(size_t size) const override { return size <= buffer.size(); }

    ~WindowsHidOutput() override {
        if (device != INVALID_HANDLE_VALUE) CloseHandle(device);
        if (completed) CloseHandle(completed);
    }

    bool write(const uint8_t* report, size_t size) override {
        if (size > buffer.size()) return false;
        // HIDCLASS requires the longest output-report length. The Bluetooth
        // report's own CRC remains at its protocol offset, before this padding.
        std::fill(buffer.begin(), buffer.end(), 0);
        memcpy(buffer.data(), report, size);
        OVERLAPPED operation {};
        operation.hEvent = completed;
        ResetEvent(completed);
        DWORD written = 0;
        if (!WriteFile(device, buffer.data(), DWORD(buffer.size()), &written, &operation)) {
            if (GetLastError() != ERROR_IO_PENDING) return false;
            if (WaitForSingleObject(completed, 40) != WAIT_OBJECT_0) {
                // Drain cancellation before destroying OVERLAPPED or reusing
                // the buffer. A stalled device must not accumulate old audio.
                CancelIoEx(device, &operation);
                GetOverlappedResult(device, &operation, &written, TRUE);
                return false;
            }
        }
        return GetOverlappedResult(device, &operation, &written, FALSE) &&
               written == buffer.size();
    }
};
#elif defined(__linux__)
class LinuxHidOutput final : public DualSenseHidOutput {
public:
    int device = -1;
    ~LinuxHidOutput() override { if (device >= 0) close(device); }
    bool write(const uint8_t* report, size_t size) override {
        const auto result = ::write(device, report, size);
        return result == static_cast<ssize_t>(size) ||
               (result < 0 && (errno == EAGAIN || errno == EINTR));
    }
    bool configure(const uint8_t* report, size_t size) override {
        ssize_t result;
        do { result = ::write(device, report, size); } while (result < 0 && errno == EINTR);
        return result == static_cast<ssize_t>(size);
    }
};
#elif defined(__APPLE__)
// IOHIDDeviceSetReport is synchronous. Its cost is logged when the backend
// closes, so slow Bluetooth submissions show up in the client log. SDL hides
// input-category messages below error level by default, so these lines use the
// application category.
constexpr auto reportPeriod = std::chrono::nanoseconds(32000000000LL / SAXENSE_RATE);

class MacHidOutput final : public DualSenseHidOutput {
public:
    IOHIDDeviceRef device = nullptr;
    bool opened = false;
    long long maxOutput = 0;
    unsigned consecutiveFailures = 0;
    uint64_t reports = 0, slowReports = 0, rejected = 0;
    std::chrono::steady_clock::duration longest {};
    std::chrono::steady_clock::time_point fullPowerAt {};
    struct LinkWatch {
        BluetoothLinkMeter meter;
        unsigned changes = 0;
        std::vector<uint8_t> input;
    };
    LinkWatch* link = nullptr;

    bool supportsReport(size_t size) const override { return size <= size_t(maxOutput); }
    bool linkAwake() const override { return link && link->meter.awake(); }

    ~MacHidOutput() override {
        if (reports)
            SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION,
                        "DualSense waveform output (IOKit): %llu reports, %llu rejected, longest write %.2f ms, %llu slower than %.2f ms",
                        (unsigned long long)reports, (unsigned long long)rejected,
                        std::chrono::duration<double, std::milli>(longest).count(),
                        (unsigned long long)slowReports,
                        std::chrono::duration<double, std::milli>(reportPeriod).count());
        // An activated device may only be released by its cancel handler.
        if (link) { IOHIDDeviceCancel(device); return; }
        if (opened) IOHIDDeviceClose(device, kIOHIDOptionsTypeNone);
        if (device) CFRelease(device);
    }

    static void inputArrived(void* context, IOReturn result, void*, IOHIDReportType, uint32_t, uint8_t*, CFIndex) {
        auto* watch = static_cast<LinkWatch*>(context);
        if (result != kIOReturnSuccess || !watch->meter.count(BluetoothLinkMeter::Clock::now())) return;
        if (++watch->changes > 20) return; // A link on the edge must not flood the log.
        const bool awake = watch->meter.awake();
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "DualSense Bluetooth link %s (%u input reports/s): controller speaker %s",
                    awake ? "stays awake" : "sleeps between polls", watch->meter.reportsPerSecond(),
                    awake ? "on" : "off, haptics only");
    }

    // Counts input reports on a private queue; SDL still receives all of them.
    // Without the count, linkAwake() stays false and only haptics are sent.
    void watchLink(size_t reportSize) {
        const dispatch_queue_t queue = dispatch_queue_create("moonlight.dualsense.link", DISPATCH_QUEUE_SERIAL);
        if (!queue) return;
        LinkWatch* const watch = link = new LinkWatch;
        watch->input.resize(reportSize);
        const IOHIDDeviceRef watched = device;
        IOHIDDeviceRegisterInputReportCallback(watched, watch->input.data(), CFIndex(reportSize), inputArrived, watch);
        IOHIDDeviceSetDispatchQueue(watched, queue);
        IOHIDDeviceSetCancelHandler(watched, ^{
            IOHIDDeviceClose(watched, kIOHIDOptionsTypeNone);
            CFRelease(watched);
            dispatch_release(queue);
            delete watch;
        });
        IOHIDDeviceActivate(watched);
    }

    IOReturn submit(const uint8_t* report, size_t size) {
        if (!size || size > size_t(maxOutput)) return kIOReturnBadArgument;
        const auto start = std::chrono::steady_clock::now();
        // IOKit takes a numbered report whole, ID byte first, as SDL's macOS
        // hidapi sends it. The Bluetooth CRC stays at its protocol offset.
        const IOReturn result = IOHIDDeviceSetReport(device, kIOHIDReportTypeOutput, report[0],
                                                     report, CFIndex(size));
        const auto elapsed = std::chrono::steady_clock::now() - start;
        ++reports;
        longest = std::max(longest, elapsed);
        if (elapsed > reportPeriod) ++slowReports;
        if (result != kIOReturnSuccess && rejected++ == 0)
            SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "DualSense waveform report 0x%02x rejected by IOKit (0x%08x)",
                        report[0], unsigned(result));
        return result;
    }

    bool write(const uint8_t* report, size_t size) override {
        const IOReturn result = submit(report, size);
        if (result == kIOReturnSuccess) { consecutiveFailures = 0; return true; }
        // A removed controller fails at once. Other rejections drop one report,
        // like EAGAIN on Linux, unless they persist for about 170 ms.
        if (result != kIOReturnNoDevice && result != kIOReturnNotAttached &&
            ++consecutiveFailures < 16) return true;
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "DualSense waveform output stopped (IOKit 0x%08x)", unsigned(result));
        return false;
    }

    bool configure(const uint8_t* report, size_t size) override {
        return submit(report, size) == kIOReturnSuccess;
    }

    // macOS turns the rumble/haptic motors down by three of seven 12.5% steps
    // when a DualSense connects over Bluetooth, and SDL never sets that field.
    // Ask for full power; repeat now and then in case macOS sets it again.
    void prepare() override {
        const auto now = std::chrono::steady_clock::now();
        if (fullPowerAt != std::chrono::steady_clock::time_point{} &&
            now - fullPowerAt < std::chrono::seconds(30)) return;
        fullPowerAt = now;
        uint8_t report[78] {};
        report[0] = 0x31;
        report[2] = 0x10;
        report[4] = 0x40; // Only the motor power byte (39) is valid; 0 = no reduction.
        uint32_t crc = ~UINT32_C(0xEADA2D49); // HID output prefix 0xA2, as in packet.h
        for (size_t i = 0; i < sizeof(report) - 4; ++i) {
            crc ^= report[i];
            for (unsigned bit = 0; bit < 8; ++bit)
                crc = (crc >> 1) ^ (UINT32_C(0xEDB88320) & (0u - (crc & 1)));
        }
        crc = ~crc;
        for (unsigned i = 0; i < 4; ++i) report[sizeof(report) - 4 + i] = uint8_t(crc >> (i * 8));
        submit(report, sizeof(report)); // A failure is counted and logged; haptics still play.
    }
};

bool numberProperty(IOHIDDeviceRef device, CFStringRef key, long long& value) {
    const CFTypeRef property = IOHIDDeviceGetProperty(device, key);
    return property && CFGetTypeID(property) == CFNumberGetTypeID() &&
           CFNumberGetValue(static_cast<CFNumberRef>(property), kCFNumberLongLongType, &value);
}

// A DualSense or DualSense Edge, on its gamepad collection.
bool isDualSense(IOHIDDeviceRef device, long long& product) {
    long long vendor = 0, page = 0, usage = 0;
    return numberProperty(device, CFSTR(kIOHIDVendorIDKey), vendor) && vendor == 0x054c &&
           numberProperty(device, CFSTR(kIOHIDProductIDKey), product) &&
           (product == 0x0ce6 || product == 0x0df2) &&
           numberProperty(device, CFSTR(kIOHIDPrimaryUsagePageKey), page) && page == 1 &&
           numberProperty(device, CFSTR(kIOHIDPrimaryUsageKey), usage) && usage == 5;
}

// Bluetooth (USB is rejected, as on Windows and Linux) with room for 0x32.
bool carriesWaveform(IOHIDDeviceRef device, long long& maxOutput) {
    const CFTypeRef transport = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDTransportKey));
    return transport && CFGetTypeID(transport) == CFStringGetTypeID() &&
           // "Bluetooth" or "BluetoothLowEnergy", matched as SDL's hidapi does.
           CFStringHasPrefix(static_cast<CFStringRef>(transport), CFSTR(kIOHIDTransportBluetoothValue)) &&
           numberProperty(device, CFSTR(kIOHIDMaxOutputReportSizeKey), maxOutput) &&
           maxOutput >= SAXENSE_REPORT_BYTES && maxOutput <= 4096;
}

// SDL's macOS hidapi names a device "DevSrvsID:<IORegistry entry ID>".
IOHIDDeviceRef deviceForPath(const char* path, uint16_t expectedProduct, long long& maxOutput) {
    static constexpr char prefix[] = "DevSrvsID:";
    if (strncmp(path, prefix, sizeof(prefix) - 1) != 0) return nullptr;
    const char* digits = path + sizeof(prefix) - 1;
    char* end = nullptr;
    errno = 0;
    const unsigned long long entry = strtoull(digits, &end, 10);
    if (end == digits || *end || errno) return nullptr;
    const io_service_t service = IOServiceGetMatchingService(MACH_PORT_NULL, IORegistryEntryIDMatching(entry));
    if (!service) return nullptr;
    IOHIDDeviceRef device = IOHIDDeviceCreate(kCFAllocatorDefault, service);
    IOObjectRelease(service);
    long long product = 0;
    if (device && isDualSense(device, product) && product == expectedProduct &&
        carriesWaveform(device, maxOutput)) return device;
    if (device) CFRelease(device);
    return nullptr;
}

// No HID path: the GameController or IOKit joystick driver owns the pad, not
// SDL's HIDAPI, so nothing says which HID device it is. GameController also
// reports an Edge as a plain DualSense. Use the pad only when it is the one
// DualSense connected on any transport; otherwise a USB pad's slot could
// drive another player's Bluetooth pad.
IOHIDDeviceRef onlyDualSense(long long& maxOutput) {
    CFMutableDictionaryRef matching = IOServiceMatching(kIOHIDDeviceKey);
    if (!matching) return nullptr;
    const int sony = 0x054c;
    if (const CFNumberRef vendor = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &sony)) {
        CFDictionarySetValue(matching, CFSTR(kIOHIDVendorIDKey), vendor);
        CFRelease(vendor);
    }
    io_iterator_t services = IO_OBJECT_NULL;
    if (IOServiceGetMatchingServices(MACH_PORT_NULL, matching, &services) != KERN_SUCCESS) return nullptr;
    IOHIDDeviceRef found = nullptr;
    unsigned pads = 0;
    while (const io_service_t service = IOIteratorNext(services)) {
        IOHIDDeviceRef device = IOHIDDeviceCreate(kCFAllocatorDefault, service);
        IOObjectRelease(service);
        if (!device) continue;
        long long product = 0;
        if (isDualSense(device, product) && ++pads == 1 && carriesWaveform(device, maxOutput)) found = device;
        else CFRelease(device);
    }
    IOObjectRelease(services);
    if (pads == 1) return found;
    if (found) CFRelease(found);
    return nullptr;
}

std::unique_ptr<DualSenseHidOutput> openMacOutput(const char* path, uint16_t product) {
    auto output = std::make_unique<MacHidOutput>();
    output->device = path ? deviceForPath(path, product, output->maxOutput)
                          : onlyDualSense(output->maxOutput);
    if (!output->device) {
        SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "No DualSense Bluetooth waveform output for this controller (%s)",
                    path ? path : "no HID path, and not a lone Bluetooth DualSense");
        return nullptr;
    }
    // Shared, not seized: SDL keeps its own handle for input and effects.
    const IOReturn result = IOHIDDeviceOpen(output->device, kIOHIDOptionsTypeNone);
    if (result != kIOReturnSuccess) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "Cannot open DualSense waveform output (IOKit 0x%08x)", unsigned(result));
        return nullptr;
    }
    output->opened = true;
    long long maxInput = 0;
    if (numberProperty(output->device, CFSTR(kIOHIDMaxInputReportSizeKey), maxInput) &&
        maxInput > 0 && maxInput <= 4096) output->watchLink(size_t(maxInput));
    SDL_LogInfo(SDL_LOG_CATEGORY_APPLICATION, "DualSense waveform output uses IOKit (%s, output reports up to %lld bytes)",
                path ? "SDL HIDAPI device" : "only DualSense connected", output->maxOutput);
    return output;
}
#endif
}

std::unique_ptr<DualSenseHidOutput> openDualSenseBluetoothOutput(SDL_GameController* controller)
{
#if (defined(_WIN32) || defined(__linux__) || defined(__APPLE__)) && SDL_VERSION_ATLEAST(2, 24, 0)
    if (!controller || SDL_GameControllerGetVendor(controller) != 0x054c ||
        (SDL_GameControllerGetProduct(controller) != 0x0ce6 &&
         SDL_GameControllerGetProduct(controller) != 0x0df2)) return nullptr;
    const char* path = SDL_GameControllerPath(controller);
#ifdef __APPLE__
    // A missing path is not fatal here; see onlyDualSense().
    return openMacOutput(path, SDL_GameControllerGetProduct(controller));
#else
    if (!path) return nullptr;

#ifdef _WIN32
    const int count = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path, -1, nullptr, 0);
    if (!count) return nullptr;
    std::vector<wchar_t> widePath(count);
    if (!MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path, -1, widePath.data(), count)) return nullptr;
    auto output = std::make_unique<WindowsHidOutput>();
    output->device = CreateFileW(widePath.data(), GENERIC_READ | GENERIC_WRITE,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
                                 OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
    if (output->device == INVALID_HANDLE_VALUE) {
        SDL_LogWarn(SDL_LOG_CATEGORY_INPUT, "Cannot open DualSense waveform output (Windows error %lu)", GetLastError());
        return nullptr;
    }
    HIDD_ATTRIBUTES attributes {};
    attributes.Size = sizeof(attributes);
    if (!HidD_GetAttributes(output->device, &attributes) || attributes.VendorID != 0x054c ||
        attributes.ProductID != SDL_GameControllerGetProduct(controller)) return nullptr;
    PHIDP_PREPARSED_DATA descriptor = nullptr;
    if (!HidD_GetPreparsedData(output->device, &descriptor)) return nullptr;
    HIDP_CAPS caps {};
    const auto status = HidP_GetCaps(descriptor, &caps);
    HidD_FreePreparsedData(descriptor);
    // These Sony devices expose 78-byte input reports on Bluetooth and
    // 64-byte input reports on USB. Reject USB, unrelated HID collections and
    // descriptors that cannot carry the waveform report; never match by name.
    if (status != HIDP_STATUS_SUCCESS || caps.UsagePage != 1 || caps.Usage != 5 ||
        caps.InputReportByteLength != 78 || caps.OutputReportByteLength < SAXENSE_REPORT_BYTES ||
        caps.OutputReportByteLength > 4096) return nullptr;
    output->buffer.resize(caps.OutputReportByteLength);
    output->completed = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!output->completed) return nullptr;
#else
    auto output = std::make_unique<LinuxHidOutput>();
    output->device = open(path, O_RDWR | O_CLOEXEC | O_NONBLOCK);
    if (output->device < 0) return nullptr;
    hidraw_devinfo info {};
    if (ioctl(output->device, HIDIOCGRAWINFO, &info) < 0 || info.bustype != BUS_BLUETOOTH ||
        info.vendor != 0x054c || info.product != SDL_GameControllerGetProduct(controller)) return nullptr;
#endif
    return output;
#endif
#else
    (void)controller;
    return nullptr;
#endif
}
