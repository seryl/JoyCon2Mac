// Unit tests for JoyCon2Mac/LatencyStats.h (LatencyWindow + DeliveryClock).
//
// Everything here is driven by synthetic timestamps: no wall clock, no
// sleeps, no allocation beyond the test's own vectors. Every assertion pins
// the behaviour the daemon relies on, including the places where the
// observed behaviour differs from the naive expectation (those are called
// out inline with "DOCUMENTED BEHAVIOUR").

#include "LatencyStats.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

int g_failures = 0;
int g_checks = 0;

void Expect(bool ok, const char *what) {
    g_checks++;
    if (!ok) {
        g_failures++;
        std::fprintf(stderr, "FAIL: %s\n", what);
    }
}

bool Near(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

void ExpectNear(double got, double want, double tol, const char *what) {
    g_checks++;
    if (!Near(got, want, tol)) {
        g_failures++;
        std::fprintf(stderr, "FAIL: %s: got %.9f want %.9f (tol %.9f)\n", what, got, want, tol);
    }
}

// ---------------------------------------------------------------- ring ----

void TestRingEmpty() {
    LatencyWindow w;
    double p50 = -1, p99 = -1, mx = -1;
    Expect(w.count == 0 && w.next == 0, "fresh ring is empty");
    Expect(!w.percentiles(p50, p99, mx), "percentiles() is false on an empty ring");
    Expect(p50 == -1 && p99 == -1 && mx == -1, "empty percentiles() leaves outputs untouched");
}

void TestRingSingleSample() {
    LatencyWindow w;
    w.add(3.25);
    double p50 = 0, p99 = 0, mx = 0;
    Expect(w.percentiles(p50, p99, mx), "percentiles() true with one sample");
    Expect(p50 == 3.25 && p99 == 3.25 && mx == 3.25, "one sample: p50 == p99 == max == the sample");
}

void TestRingKeepsLast256() {
    LatencyWindow w;
    Expect(LatencyWindow::kCapacity == 256, "ring capacity is 256");
    for (int i = 0; i < 300; i++) w.add(static_cast<double>(i));
    Expect(w.count == 256, "count saturates at 256");
    Expect(w.next == 300 % 256, "ring cursor wraps modulo capacity");

    // The ring must hold exactly {44 .. 299}: the 44 oldest were dropped.
    std::vector<double> held(w.samplesMs, w.samplesMs + w.count);
    std::sort(held.begin(), held.end());
    bool exact = held.size() == 256;
    for (size_t i = 0; exact && i < held.size(); i++) exact = held[i] == 44.0 + static_cast<double>(i);
    Expect(exact, "ring holds exactly the last 256 samples (oldest dropped)");

    double p50 = 0, p99 = 0, mx = 0;
    Expect(w.percentiles(p50, p99, mx), "percentiles() on a full ring");
    // sorted index (256-1)/2 = 127 -> 44 + 127; index min(255, 256*99/100 = 253) -> 44 + 253.
    Expect(p50 == 171.0, "full ring p50 is sorted[127]");
    Expect(p99 == 297.0, "full ring p99 is sorted[253]");
    Expect(mx == 299.0, "full ring max is the newest/largest sample");
}

void TestRingPartialFill() {
    {
        LatencyWindow w;
        for (int i = 10; i >= 1; i--) w.add(static_cast<double>(i));   // reverse order on purpose
        double p50 = 0, p99 = 0, mx = 0;
        Expect(w.percentiles(p50, p99, mx), "percentiles() with 10 samples");
        Expect(p50 == 5.0, "10 samples: p50 is sorted[(10-1)/2 = 4] = 5");
        Expect(p99 == 10.0, "10 samples: p99 is sorted[min(9, 990/100 = 9)] = 10");
        Expect(mx == 10.0, "10 samples: max = 10");
    }
    {
        LatencyWindow w;
        for (int i = 1; i <= 100; i++) w.add(static_cast<double>(i));
        double p50 = 0, p99 = 0, mx = 0;
        w.percentiles(p50, p99, mx);
        Expect(p50 == 50.0, "100 samples: p50 is sorted[49] = 50");
        // DOCUMENTED BEHAVIOUR: the p99 index is floor(n * 99 / 100) clamped
        // to n - 1, i.e. 99 here, which is the maximum. Strict nearest-rank
        // (ceil(0.99 n) - 1 = 98) would report 99.0. This is the rule the
        // daemon's log lines have always used; keep it unless the format
        // string documents a change.
        Expect(p99 == 100.0, "100 samples: p99 is sorted[99] = 100 (floor(0.99n) rule)");
        Expect(mx == 100.0, "100 samples: max = 100");
    }
    {
        LatencyWindow w;
        for (int i = 1; i <= 200; i++) w.add(static_cast<double>(i));
        double p50 = 0, p99 = 0, mx = 0;
        w.percentiles(p50, p99, mx);
        Expect(p50 == 100.0, "200 samples: p50 is sorted[99] = 100 (lower median)");
        Expect(p99 == 199.0, "200 samples: p99 is sorted[198] = 199");
        Expect(mx == 200.0, "200 samples: max = 200");
    }
    {
        LatencyWindow w;
        w.add(7.0);
        w.add(1.0);
        double p50 = 0, p99 = 0, mx = 0;
        w.percentiles(p50, p99, mx);
        Expect(p50 == 1.0, "2 samples: p50 is the lower of the two");
        Expect(p99 == 7.0 && mx == 7.0, "2 samples: p99 == max == the larger");
    }
}

void TestRingTies() {
    {
        LatencyWindow w;
        for (int i = 0; i < 256; i++) w.add(2.5);
        double p50 = 0, p99 = 0, mx = 0;
        w.percentiles(p50, p99, mx);
        Expect(p50 == 2.5 && p99 == 2.5 && mx == 2.5, "all-equal samples: p50 == p99 == max");
    }
    {
        LatencyWindow w;
        const double in[] = {5, 5, 5, 1, 9, 9, 9};
        for (double v : in) w.add(v);
        double p50 = 0, p99 = 0, mx = 0;
        w.percentiles(p50, p99, mx);
        // sorted: 1 5 5 5 9 9 9 ; i50 = 3 ; i99 = min(6, 693/100 = 6) = 6
        Expect(p50 == 5.0, "ties: p50 picks the tied median value");
        Expect(p99 == 9.0 && mx == 9.0, "ties: p99 and max pick the tied maximum");
    }
}

void TestRingOrderIndependentAndNonMutating() {
    // Same multiset in two insertion orders must yield identical readouts,
    // and the readout must not reorder the ring.
    LatencyWindow sorted, shuffled;
    std::vector<double> values;
    uint32_t lcg = 12345u;
    for (int i = 0; i < 256; i++) {
        lcg = lcg * 1664525u + 1013904223u;
        values.push_back(static_cast<double>(lcg % 1000) / 10.0);
    }
    for (double v : values) shuffled.add(v);
    std::vector<double> asc = values;
    std::sort(asc.begin(), asc.end());
    for (double v : asc) sorted.add(v);

    double before[LatencyWindow::kCapacity];
    std::memcpy(before, shuffled.samplesMs, sizeof(before));

    double a50 = 0, a99 = 0, amx = 0, b50 = 0, b99 = 0, bmx = 0;
    Expect(sorted.percentiles(a50, a99, amx) && shuffled.percentiles(b50, b99, bmx),
           "percentiles() on both orderings");
    Expect(a50 == b50 && a99 == b99 && amx == bmx, "percentiles are insertion-order independent");
    Expect(a50 == asc[127] && a99 == asc[253] && amx == asc[255],
           "percentiles match the sorted reference at indices 127 / 253 / 255");
    Expect(std::memcmp(before, shuffled.samplesMs, sizeof(before)) == 0,
           "percentiles() does not reorder the ring");
}

// -------------------------------------------------------------- clock ----

const double kCreepSeconds = 0.00002;   // 20 us per packet, same as the header
const double kTolMs = 1e-6;             // 1 ns: floating-point slack only

void TestClockFirstPacketAnchors() {
    DeliveryClock c;
    double age = -123.0;
    Expect(!c.valid, "fresh clock is invalid");
    Expect(!deliveryAgeMs(c, 1000, 10.0, age), "first packet returns false (anchor only)");
    Expect(age == -123.0, "first packet leaves ageMs untouched (no sample)");
    Expect(c.valid, "first packet validates the clock");
    Expect(c.lastDeviceMillis == 1000, "first packet records the header clock");
    Expect(c.deviceSeconds == 0.0, "anchor resets unwrapped device time to 0");
    Expect(c.offset == 10.0, "anchor sets offset = hostNow");
}

void TestClockFirstPacketLargeHeaderStillAnchors() {
    // A header above INT32_MAX casts negative on the first delta; the
    // !valid branch must still anchor it.
    DeliveryClock c;
    double age = -1;
    Expect(!deliveryAgeMs(c, 0x90000000u, 5.0, age), "first packet with header > INT32_MAX anchors");
    Expect(c.valid && c.offset == 5.0 && c.lastDeviceMillis == 0x90000000u, "large-header anchor state");
    Expect(deliveryAgeMs(c, 0x90000000u + 15u, 5.015, age), "second packet after large-header anchor measures");
    ExpectNear(age, 0.0, kTolMs, "on-time packet after large-header anchor reads 0");
}

void TestClockOnTimeReadsZero() {
    DeliveryClock c;
    double age = -1;
    deliveryAgeMs(c, 1000, 10.0, age);
    for (int k = 1; k <= 500; k++) {
        const uint32_t dev = 1000u + 15u * static_cast<uint32_t>(k);
        const double host = 10.0 + 0.015 * k;
        Expect(deliveryAgeMs(c, dev, host, age), "on-time packet yields a sample");
        ExpectNear(age, 0.0, kTolMs, "on-time packet reads 0 ms");
    }
    // DOCUMENTED BEHAVIOUR: on exactly on-time packets the +20 us creep is
    // clamped away by the min() every packet, so the offset stays pinned at
    // the anchor and no creep is visible from the outside.
    ExpectNear(c.offset, 10.0, 1e-9, "offset stays at the anchor on a perfectly on-time stream");
}

void TestClockLatePacketReadsLateness() {
    DeliveryClock c;
    double age = -1;
    deliveryAgeMs(c, 1000, 10.0, age);
    // Second packet: header +15 ms, host +18 ms -> 3 ms late.
    Expect(deliveryAgeMs(c, 1015, 10.018, age), "late packet yields a sample");
    // DOCUMENTED BEHAVIOUR: the offset creeps +20 us before the age is
    // taken, so a packet L ms late reads L - 0.02 ms, not L exactly.
    ExpectNear(age, 3.0 - 0.02, kTolMs, "3 ms late packet reads 2.98 ms (lateness minus one creep step)");
    ExpectNear(c.offset, 10.0 + kCreepSeconds, 1e-12, "late packet lets the offset creep up by 20 us");
}

void TestClockEarlyPacketSnapsToZero() {
    DeliveryClock c;
    double age = -1;
    deliveryAgeMs(c, 1000, 10.0, age);
    deliveryAgeMs(c, 1015, 10.018, age);                 // 3 ms late, offset = 10.00002
    // Third packet: header +30 ms from anchor, host 10.028 -> 2 ms EARLIER
    // than the anchor predicted, so the offset must snap down to it.
    Expect(deliveryAgeMs(c, 1030, 10.028, age), "early packet yields a sample");
    ExpectNear(age, 0.0, kTolMs, "early packet reads 0 ms");
    ExpectNear(c.offset, 10.028 - 0.030, 1e-12, "early packet snaps offset = hostNow - deviceSeconds");
    // A packet that is now exactly on time against the NEW minimum reads 0,
    // and one that is 1 ms late against it reads 1 - 0.02.
    Expect(deliveryAgeMs(c, 1045, 9.998 + 0.045, age), "on-time packet after snap");
    ExpectNear(age, 0.0, kTolMs, "on-time packet after the snap reads 0");
    Expect(deliveryAgeMs(c, 1060, 9.998 + 0.060 + 0.001, age), "late packet after snap");
    ExpectNear(age, 1.0 - 0.02, kTolMs, "1 ms late after the snap reads 0.98 ms");
}

void TestClockCreepOnConsistentlyLateStream() {
    // Anchor on one least-delayed packet, then deliver every packet exactly
    // 5 ms later than that minimum predicts. The offset creeps +20 us per
    // packet, so the k-th late packet reads 5 - 0.02 k ms until the offset
    // has absorbed the whole 5 ms (k = 250), after which it reads 0 and the
    // min() stops the creep from overshooting.
    DeliveryClock c;
    double age = -1;
    deliveryAgeMs(c, 1000, 10.0, age);
    for (int k = 1; k <= 300; k++) {
        const uint32_t dev = 1000u + 15u * static_cast<uint32_t>(k);
        const double host = 10.0 + 0.015 * k + 0.005;
        Expect(deliveryAgeMs(c, dev, host, age), "late-stream packet yields a sample");
        const double want = k < 250 ? 5.0 - 0.02 * k : 0.0;
        if (k == 1 || k == 10 || k == 100 || k == 249 || k == 250 || k == 300) {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "late stream packet %d reads %.2f ms", k, want);
            ExpectNear(age, want, kTolMs, buf);
        } else {
            ExpectNear(age, want, kTolMs, "late stream creep schedule");
        }
    }
    ExpectNear(c.offset, 10.005, 1e-9, "offset converged onto the consistently-late arrival");
}

void TestClockResetOnNegativeDelta() {
    DeliveryClock c;
    double age = -1;
    deliveryAgeMs(c, 2000, 10.0, age);
    Expect(deliveryAgeMs(c, 2015, 10.015, age), "packet before reset measures");
    age = -77.0;
    // Controller clock jumped backwards (reboot): must re-anchor silently.
    Expect(!deliveryAgeMs(c, 1500, 10.030, age), "negative header delta returns false");
    Expect(age == -77.0, "negative header delta produces no sample");
    Expect(c.valid && c.deviceSeconds == 0.0 && c.offset == 10.030 && c.lastDeviceMillis == 1500,
           "negative header delta re-anchors on the current packet");
    Expect(deliveryAgeMs(c, 1515, 10.045, age), "packet after reset measures against the new anchor");
    ExpectNear(age, 0.0, kTolMs, "on-time packet after a reset reads 0");
}

void TestClockResetOnLongGap() {
    {
        DeliveryClock c;
        double age = -1;
        deliveryAgeMs(c, 1000, 10.0, age);
        age = -77.0;
        Expect(!deliveryAgeMs(c, 1000 + 5001, 15.001, age), "header delta of 5001 ms returns false");
        Expect(age == -77.0, "long gap produces no sample");
        Expect(c.deviceSeconds == 0.0 && c.offset == 15.001 && c.lastDeviceMillis == 6001,
               "long gap re-anchors on the current packet");
        Expect(deliveryAgeMs(c, 6016, 15.016, age), "packet after the gap measures");
        ExpectNear(age, 0.0, kTolMs, "on-time packet after a long gap reads 0");
    }
    {
        // Boundary: exactly 5000 ms is still accepted as a normal delta.
        DeliveryClock c;
        double age = -1;
        deliveryAgeMs(c, 1000, 10.0, age);
        Expect(deliveryAgeMs(c, 6000, 15.0, age), "header delta of exactly 5000 ms is accepted");
        ExpectNear(age, 0.0, kTolMs, "on-time 5000 ms delta reads 0");
        ExpectNear(c.deviceSeconds, 5.0, 1e-12, "5000 ms delta unwrapped to 5 s");
    }
}

void TestClockUint32Wrap() {
    DeliveryClock c;
    double age = -1;
    // Anchor just below the wrap point, then step across it.
    const uint32_t start = 0xFFFFFFF0u;
    deliveryAgeMs(c, start, 100.0, age);
    Expect(deliveryAgeMs(c, start + 15u, 100.015, age), "packet before the wrap measures");   // 0xFFFFFFFF
    ExpectNear(age, 0.0, kTolMs, "on-time packet at 0xFFFFFFFF reads 0");
    Expect(deliveryAgeMs(c, start + 30u, 100.030, age), "packet across the wrap measures");   // 0x0000000E
    Expect(c.lastDeviceMillis == 0x0000000Eu, "header wrapped to a small value");
    ExpectNear(age, 0.0, kTolMs, "on-time packet across the wrap reads 0 (no spurious reset)");
    ExpectNear(c.deviceSeconds, 0.030, 1e-12, "device time continues through the wrap");
    // And a late one just after the wrap still reads lateness - creep.
    Expect(deliveryAgeMs(c, start + 45u, 100.045 + 0.002, age), "late packet after the wrap measures");
    ExpectNear(age, 2.0 - 0.02, kTolMs, "2 ms late after the wrap reads 1.98 ms");
}

// -------------------------------------------------------- determinism ----

struct Run {
    std::vector<double> ages;
    std::vector<int> flags;
    double p50 = 0, p99 = 0, mx = 0;
    bool havePercentiles = false;
};

Run Replay(const std::vector<uint32_t> &dev, const std::vector<double> &host) {
    Run r;
    DeliveryClock c;
    LatencyWindow w;
    for (size_t i = 0; i < dev.size(); i++) {
        double age = -1;
        const bool ok = deliveryAgeMs(c, dev[i], host[i], age);
        r.flags.push_back(ok ? 1 : 0);
        r.ages.push_back(ok ? age : -1);
        if (ok) w.add(age);
    }
    r.havePercentiles = w.percentiles(r.p50, r.p99, r.mx);
    return r;
}

void TestDeterminism() {
    // A seeded pseudo-random stream with jitter, one backwards jump, one
    // long gap and a wrap, replayed twice from fresh state: bit-identical.
    std::vector<uint32_t> dev;
    std::vector<double> host;
    uint32_t lcg = 2024u;
    uint32_t d = 0xFFFFF000u;
    double h = 50.0;
    for (int i = 0; i < 2000; i++) {
        lcg = lcg * 1664525u + 1013904223u;
        const uint32_t jitterUs = lcg % 4000u;                      // 0..4 ms late
        d += 15u;
        h += 0.015;
        if (i == 700) { d -= 100000u; }                             // controller clock went backwards
        if (i == 1300) { d += 7000u; h += 7.0; }                    // > 5000 ms gap
        dev.push_back(d);
        host.push_back(h + jitterUs * 1e-6);
    }
    const Run a = Replay(dev, host);
    const Run b = Replay(dev, host);
    Expect(a.flags == b.flags, "determinism: same validity flags on replay");
    Expect(a.ages.size() == b.ages.size() &&
           std::memcmp(a.ages.data(), b.ages.data(), a.ages.size() * sizeof(double)) == 0,
           "determinism: bit-identical ages on replay");
    Expect(a.havePercentiles && b.havePercentiles && a.p50 == b.p50 && a.p99 == b.p99 && a.mx == b.mx,
           "determinism: identical percentiles on replay");
    // Sanity on the shape: three anchors (first packet, backwards jump, gap).
    int anchors = 0;
    for (int f : a.flags) anchors += f == 0;
    Expect(anchors == 3, "stream produced exactly three anchors (start, reset, gap)");
    bool nonNegative = true;
    for (size_t i = 0; i < a.ages.size(); i++) if (a.flags[i] && a.ages[i] < -kTolMs) nonNegative = false;
    Expect(nonNegative, "delivery age is never negative (min-filter invariant)");
    Expect(a.mx <= 4.0 + kTolMs, "max delivery age never exceeds the injected jitter");
}

}  // namespace

int main() {
    TestRingEmpty();
    TestRingSingleSample();
    TestRingKeepsLast256();
    TestRingPartialFill();
    TestRingTies();
    TestRingOrderIndependentAndNonMutating();

    TestClockFirstPacketAnchors();
    TestClockFirstPacketLargeHeaderStillAnchors();
    TestClockOnTimeReadsZero();
    TestClockLatePacketReadsLateness();
    TestClockEarlyPacketSnapsToZero();
    TestClockCreepOnConsistentlyLateStream();
    TestClockResetOnNegativeDelta();
    TestClockResetOnLongGap();
    TestClockUint32Wrap();

    TestDeterminism();

    if (g_failures) {
        std::fprintf(stderr, "latency_stats_tests: %d of %d checks FAILED\n", g_failures, g_checks);
        return 1;
    }
    std::printf("latency_stats_tests: all %d checks passed\n", g_checks);
    return 0;
}
