// Latency instrumentation for the input path: a fixed-size sample ring with
// percentile readout, and a delivery clock that maps the controller's own
// millisecond header clock onto host time so the per-packet delivery jitter
// can be measured without any extra round trip.
//
// Header-only, dependency-free C++17 (no Foundation). The daemon (main.mm)
// includes this and keeps one `LatencyWindow` for processing time, one for
// delivery age and one `DeliveryClock` per Joy-Con side. The unit test
// tests/LatencyStatsTests.cpp pins the exact semantics documented below.
//
// What is measured, and in what units
// -----------------------------------
// `LatencyWindow`   Last `kCapacity` (256) samples, in MILLISECONDS (double).
//                   `percentiles()` reports p50 / p99 / max over whatever is
//                   currently in the ring (fewer than 256 samples until the
//                   ring has filled once). Index rule, 0-based over the
//                   sorted samples of count n:
//                       p50  -> (n - 1) / 2            (lower median)
//                       p99  -> min(n - 1, n * 99 / 100)
//                       max  -> largest sample
//                   Storage is fixed; the readout sorts a stack copy, so the
//                   ring is never reordered and nothing is heap-allocated.
//
// `DeliveryClock`   State for `deliveryAgeMs()`. `deviceSeconds` is the
//                   controller's header clock since the last anchor,
//                   unwrapped to SECONDS; `offset` is host seconds minus
//                   device seconds, min-filtered: the least-delayed packet
//                   seen so far defines zero.
//
// `deliveryAgeMs()` Given the packet's 32-bit millisecond header (bytes 0..3
//                   of the input report, little-endian) and the host arrival
//                   time in SECONDS, yields how much LATER than predicted the
//                   packet arrived, in MILLISECONDS. Semantics:
//                     * first packet after construction / reset: anchors
//                       (offset := hostNow, deviceSeconds := 0) and returns
//                       false; `ageMs` is left untouched;
//                     * header delta < 0 ms or > 5000 ms (controller reboot,
//                       reconnect, long stall): re-anchor exactly as above,
//                       returns false, no sample is produced; a delta of
//                       exactly 5000 ms is still accepted;
//                     * header wrap at 2^32 ms is handled by the uint32
//                       subtraction before the int32 cast;
//                     * otherwise the offset creeps UP by 20 us per packet
//                       (so crystal drift cannot pin it to a stale minimum)
//                       and SNAPS DOWN whenever a packet arrives sooner than
//                       predicted, which makes that packet read 0; a packet
//                       that is late by L ms reads L minus the creep the
//                       offset has accumulated since the minimum was set
//                       (never below 0).
//                   Same constants and semantics as MouseEmitter's DeviceClock.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

struct LatencyWindow {
    static constexpr size_t kCapacity = 256;
    double samplesMs[kCapacity];
    size_t count = 0;   // <= kCapacity
    size_t next = 0;    // ring cursor

    void add(double ms) {
        samplesMs[next] = ms;
        next = (next + 1) % kCapacity;
        if (count < kCapacity) count++;
    }
    // False until there is at least one sample. Sorts a stack copy, so the
    // ring itself never moves and nothing is allocated.
    bool percentiles(double &p50, double &p99, double &maximum) const {
        if (count == 0) return false;
        double scratch[kCapacity];
        std::copy(samplesMs, samplesMs + count, scratch);
        const size_t i50 = (count - 1) / 2;
        const size_t i99 = std::min(count - 1, (count * 99) / 100);
        std::nth_element(scratch, scratch + i50, scratch + count);
        p50 = scratch[i50];
        std::nth_element(scratch + i50, scratch + i99, scratch + count);
        p99 = scratch[i99];
        maximum = *std::max_element(scratch + i99, scratch + count);
        return true;
    }
};

struct DeliveryClock {
    bool valid = false;
    uint32_t lastDeviceMillis = 0;
    double deviceSeconds = 0;   // unwrapped device time
    double offset = 0;          // host seconds - device seconds, min-filtered
};

// Returns false on the first packet after a (re)connect, when there is no
// offset to measure against yet. The offset snaps down whenever a packet
// arrives sooner than predicted and creeps up 20 us per packet so crystal
// drift cannot pin it to a stale minimum (same constants as DeviceClock).
inline bool deliveryAgeMs(DeliveryClock &clock, uint32_t deviceMillis, double hostNow, double &ageMs) {
    const int32_t deltaMillis = static_cast<int32_t>(deviceMillis - clock.lastDeviceMillis);
    clock.lastDeviceMillis = deviceMillis;
    if (!clock.valid || deltaMillis < 0 || deltaMillis > 5000) {
        clock.valid = true;
        clock.deviceSeconds = 0;
        clock.offset = hostNow;
        return false;
    }
    clock.deviceSeconds += deltaMillis / 1000.0;
    clock.offset = std::min(clock.offset + 0.00002, hostNow - clock.deviceSeconds);
    ageMs = (hostNow - (clock.deviceSeconds + clock.offset)) * 1000.0;
    return true;
}
