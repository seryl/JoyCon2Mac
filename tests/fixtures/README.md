# Capture fixtures

Raw Joy-Con 2 BLE input reports recorded with the daemon's `captureIMU`
control command: one line per packet, `<uptime ns> <L|R> <hex bytes>`.

| File | What happened |
|---|---|
| `capture-2026-12-29-rest.txt` | 20 s, both Joy-Cons face up on a desk, a short lift of the left one at the start. |
| `capture-2026-12-29-buttons-rotation.txt` | 40 s. Presses in order, about two seconds each (seconds after the side's first packet; both sides start within 20 ms of each other): Minus 2.8–4.8, Plus 6.4–8.5, Capture 10.2–12.2, Home 13.6–15.8, left stick click 17.7–19.5, right stick click 21.1–23.0, Left SL 24.8–26.2, Left SR 27.7–29.7, Right SL 31.5–33.2, Right SR 34.5–36.3 (R brushed as well 34.5–35.1), A 37.3–38.8, X 39.7 to the end. Both controllers rotated through pitch and roll, the left from t=0 to t=30, the right to t=38; both end at rest, tilted on the desk. |

Facts established from them (see `tests/CaptureFixtureTests.cpp`): button bits,
stick offsets, the magnetometer at 0x19..0x1E, the ms timestamp at 0x00 and
the µs timestamp at 0x2A, a 30 ms packet period per side (median header-ms
delta 30, median µs delta 30000, on both sides of both files).
