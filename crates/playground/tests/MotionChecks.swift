import Foundation

@main
struct MotionChecks {
    static func main() {
        var ledger = RetirementLedger()
        var pending = 4_300_000.0
        var reserved = 5
        var dropped = 2
        ledger.settle(debt: &pending, reserved: &reserved, skipped: &dropped)
        ledger.settle(debt: &pending, reserved: &reserved, skipped: &dropped)
        precondition(ledger.outstandingNS == 104_300_000 && ledger.inFlightSteps == 5 && ledger.dropped == 2)
        precondition(pending == 0 && reserved == 0 && dropped == 0)
        pending = 10_000_000
        reserved = 2
        dropped = 3
        ledger.settle(debt: &pending, reserved: &reserved, skipped: &dropped)
        precondition(
            ledger.pendingNS == 14_300_000 && ledger.outstandingNS == 154_300_000 && ledger.inFlightSteps == 7
                && ledger.dropped == 5)
        var clock = MotionClock()
        func step(
            _ world: Int, _ tick: Int, _ debt: Double, _ count: Int, speed: Double = 1, paused: Bool = false,
            raw: Bool = false, cut: Bool = false
        ) -> Phase {
            clock.project(
                generation: world, tick: tick, debt: debt, reserved: count, speed: speed,
                canUsePrior: tick > 1, paused: paused, smoothing: !raw, jumped: cut)
        }
        _ = step(1, 0, 0, 0)
        let a = step(1, 25, 26_494_417, 0)
        let b = step(1, 25, 14_833_459, 1)
        precondition(b.cursor > a.cursor && b.logical > a.logical)
        let c = step(1, 25, 1_000_000, 1)
        precondition(c.cursor == b.cursor)
        precondition(step(1, 25, 0, 0, paused: true).alpha == 1)
        precondition(step(1, 26, 0, 0, paused: true).cursor == 520_000_000)
        precondition(step(1, 26, 0, 0).cursor == 520_000_000)
        precondition(step(1, 27, 0, 0, raw: true).alpha == 1)
        precondition(step(1, 28, 99_000_000, 0, cut: true).cursor == 560_000_000)
        precondition(step(2, 0, 0, 0).cursor == 0)
        for tick in 1...250 {
            for d in 0...7 {
                let result = step(2, tick, Double(d) * 3_000_000, d % 2, speed: Double(1 << (d % 3)))
                precondition((0...1).contains(result.alpha) && result.cursor <= Double(tick) * MotionClock.step)
            }
        }
        var fast = MotionClock()
        func test(_ tick: Int, _ speed: Double, _ hz: Int, paused: Bool = false) -> Phase {
            fast.project(
                generation: 7, tick: tick, debt: 14_000_000, reserved: 0, speed: speed, canUsePrior: true,
                paused: paused, smoothing: true, jumped: false, displayHz: hz)
        }
        _ = test(104, 4, 120)
        let r = test(105, 4, 120)
        let t = test(106, 4, 120)
        precondition(r.reason == "fast" && r.alpha == 1 && t.cursor > r.cursor && t.progress == "advanced")
        precondition(test(106, 4, 120).progress == "held_no_tick")
        precondition(test(107, 2, 120).progress == "held_new_tick")
        precondition(test(108, 2, 120).reason == "blend")
        precondition(test(109, 2, 60).reason == "fast")
        precondition(test(109, 2, 120).cursor == 109 * MotionClock.step)
        precondition(test(110, 4, 120, paused: true).reason == "paused")
        precondition(test(111, 1, 120).reason == "blend")
        print("OK: 4x latest endpoint, 2x at 120/60, switch, pause and held accounting")
        print(
            "OK: double reset, reserved step retirement, drop totals, 2000 monotonic samples, pause/step and cuts")
    }
}
