// Tests for the 3D view's automatic recentering. Build and run:
//
//   swiftc -parse-as-library JoyCon2MacApp/OrientationModel.swift \
//       tests/HeadingReferenceTests.swift -o /tmp/heading_reference_tests
//   /tmp/heading_reference_tests
import Foundation
import simd

private var failures = 0
private func check(_ ok: Bool, _ message: String) {
    print("\(ok ? "ok  " : "FAIL") \(message)")
    if !ok { failures += 1 }
}

private func pose(yaw: Double, roll: Double = 0) -> simd_quatd {
    simd_quatd(angle: yaw * .pi / 180, axis: SIMD3(0, 0, 1))
        * simd_quatd(angle: roll * .pi / 180, axis: SIMD3(0, 1, 0))
}

/// One Joy-Con sending 30 reports a second.
private struct Player {
    let reference = HeadingReference()
    var time = 100.0

    mutating func play(_ seconds: Double, stabilized: Bool = false, _ path: (Double) -> simd_quatd?) {
        for i in 0..<Int(seconds * 30) {
            reference.update(path(Double(i) / 30), at: time, stabilized: stabilized)
            time += 1.0 / 30
        }
    }

    func shownYaw(_ q: simd_quatd) -> Double { JoyConPose.angles(of: reference.apply(to: q)).yaw }
}

@main
enum HeadingReferenceTests {
    static func main() {
        var p = Player()
        check(abs(p.shownYaw(pose(yaw: 70))) < 0.001, "straight ahead before any report")
        p.play(0.1) { _ in pose(yaw: 70) }
        check(abs(p.shownYaw(pose(yaw: 80)) - 10) < 0.001, "the first report sets straight ahead")

        p.play(0.9) { _ in pose(yaw: 80) }
        check(abs(p.shownYaw(pose(yaw: 80)) - 10) < 0.001, "no recentering before it has been still")
        p.play(6) { _ in pose(yaw: 80) }
        check(abs(p.shownYaw(pose(yaw: 80))) < 0.2, "held still at 10 degrees recenters")

        p = Player()
        p.play(0.1) { _ in pose(yaw: 0) }
        p.play(10) { _ in pose(yaw: 20) }
        check(abs(p.shownYaw(pose(yaw: 20)) - 20) < 0.001, "held still at 20 degrees stays turned")

        p = Player()
        p.play(4) { pose(yaw: 3 * $0) }
        check(abs(p.shownYaw(pose(yaw: 12)) - 12) < 0.5, "a slow turn is not recentered")

        p = Player()
        p.play(0.1) { _ in pose(yaw: 175) }
        p.play(8) { _ in pose(yaw: -177) }
        check(abs(p.shownYaw(pose(yaw: -177))) < 0.2, "recenters across the 180 degree wrap")

        // Restated 2026-12-30: heading is the twist about world up, which is
        // steady on the long edge (mouse mode's pose), so recentering works
        // there like anywhere else. The old edge-based heading had no value
        // there and this test asserted that it was left alone.
        p = Player()
        p.play(0.1) { _ in pose(yaw: 0, roll: 85) }
        p.play(8) { _ in pose(yaw: 8, roll: 85) }
        check(abs(p.shownYaw(pose(yaw: 8, roll: 85))) < 0.2, "on its long edge it recenters like anywhere else")

        // Rolling through the long-edge stand must not jump the readout.
        var previous = JoyConPose.angles(of: pose(yaw: 30, roll: 0)).yaw
        var worstJump = 0.0
        for step in 1...180 {
            let yaw = JoyConPose.angles(of: pose(yaw: 30, roll: Double(step))).yaw
            worstJump = max(worstJump, abs(yaw - previous))
            previous = yaw
        }
        check(worstJump < 1.0, "yaw readout is continuous through the vertical roll (worst step \(worstJump))")

        // Near face-down the heading is not trusted for recentering.
        p = Player()
        p.play(0.1) { _ in pose(yaw: 0, roll: 170) }
        p.play(8) { _ in pose(yaw: 8, roll: 170) }
        check(abs(p.shownYaw(pose(yaw: 8, roll: 170)) - 8) < 0.01, "face-down it is left alone")

        p = Player()
        p.play(1) { _ in pose(yaw: 0) }
        p.play(0.1) { _ in nil }
        p.play(0.1) { _ in pose(yaw: 90) }
        check(abs(p.shownYaw(pose(yaw: 90))) < 0.001, "reconnecting sets straight ahead again")

        p.reference.reset()
        p.play(0.1) { _ in pose(yaw: -40) }
        check(abs(p.shownYaw(pose(yaw: -40))) < 0.001, "double-click sets straight ahead")

        p = Player()
        p.play(0.1, stabilized: true) { _ in pose(yaw: 70) }
        check(abs(p.shownYaw(pose(yaw: 80)) - 10) < 0.001, "first stabilised report sets straight ahead")
        p.play(8, stabilized: true) { _ in pose(yaw: 80) }
        check(abs(p.shownYaw(pose(yaw: 80)) - 10) < 0.001, "a magnetometer-held heading is not recentered")
        p.play(8) { _ in pose(yaw: 80) }
        check(abs(p.shownYaw(pose(yaw: 80))) < 0.2, "recentering resumes once the hold is gone")
        p.reference.reset()
        p.play(0.1, stabilized: true) { _ in pose(yaw: 80) }
        check(abs(p.shownYaw(pose(yaw: 80))) < 0.001, "reset still works while held")

        print(failures == 0 ? "HeadingReference tests passed" : "\(failures) failed")
        exit(failures == 0 ? 0 : 1)
    }
}
