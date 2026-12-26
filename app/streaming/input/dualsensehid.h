// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "SDL_compat.h"
#include <cstddef>
#include <cstdint>
#include <memory>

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
#endif
};

std::unique_ptr<DualSenseHidOutput> openDualSenseBluetoothOutput(SDL_GameController* controller);
