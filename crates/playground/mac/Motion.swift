import Foundation
import Metal

/// Outstanding, retired and skipped time are distinct. Retiring the same
/// user action twice before the worker returns must not re-charge the request.
struct RetirementLedger {
    private(set) var dropped = 0
    private(set) var pendingNS: Double = 0
    private(set) var inFlightSteps = 0
    var outstandingNS: Double { pendingNS + Double(inFlightSteps) * MotionClock.step }
    mutating func settle(debt: inout Double, reserved: inout Int, skipped: inout Int) {
        pendingNS += debt
        inFlightSteps += reserved
        dropped += skipped
        debt = 0
        reserved = 0
        skipped = 0
    }
}

/// Render time is absolute within one world, not debt modulo the step length.
struct Phase {
    let previousTick: Int
    let tick: Int
    let target: Double
    let logical: Double
    let cursor: Double
    let alpha: Float
    let prior: Bool
    let reason: String
    let progress: String
}

struct MotionClock {
    static let step = 20_000_000.0
    private var world = -1
    private var rendered = 0.0
    private var lastTick = -1
    mutating func project(
        generation: Int, tick: Int, debt: Double, reserved: Int,
        speed: Double, canUsePrior: Bool, paused: Bool, smoothing: Bool,
        jumped: Bool, reserveNS: Double = 20_000_000, displayHz: Int = 120
    ) -> Phase {
        let interval = Self.step
        let end = Double(tick) * interval
        let changed = world != generation
        if changed {
            world = generation
            rendered = 0
        }
        let clock = end + debt + Double(reserved) * interval
        // One logic step plus up to one extra step for the pipe and drawable.
        // At or above the requested display cadence, accelerated simulation
        // advances by whole ticks. Never invent a blend to inflate motion counts.
        let fast = speed > 1 && speed * 50 >= Double(max(1, displayHz))
        let target = fast ? end : max(0, clock - interval - speed * reserveNS)
        let reason: String
        if paused {
            reason = "paused"
        } else if !smoothing {
            reason = "raw"
        } else if changed || tick == 0 {
            reason = "reset"
        } else if fast {
            reason = "fast"
        } else if jumped {
            reason = "break"
        } else {
            reason = "blend"
        }
        let floor = max(0, end - (canUsePrior ? 2 : 1) * interval)
        let value = reason == "blend" ? min(end, max(floor, target, rendered)) : end
        let stalled = value <= rendered && !changed
        precondition(value >= rendered && value <= end, "non-monotonic motion cursor")
        let progress =
            changed ? "initial" : (!stalled ? "advanced" : (tick > lastTick ? "held_new_tick" : "held_no_tick"))
        lastTick = tick
        rendered = value
        let prior = canUsePrior && value < end - interval
        let to = tick - (prior ? 1 : 0)
        let from = max(0, to - 1)
        let a = to > from ? Float(min(1, max(0, (value - Double(from) * interval) / interval))) : 1
        return Phase(
            previousTick: from, tick: to, target: target, logical: clock, cursor: value,
            alpha: a, prior: prior,
            reason: reason == "blend" && value == end ? (stalled ? "stall" : "endpoint") : reason,
            progress: progress)
    }
}

/// Reads eight measured vertex inputs from the actual display command buffer.
/// Retain the matching immutable GPU buffers through completion, never until a later tick.
struct MotionProbe {
    let current: Packet
    let pair: Packet
    let output: MTLBuffer
    let info: Phase
    let scale: Float
    let zoom: Float
    let center: SIMD2<Float>
    let width: Float
    let height: Float
    let frame: Int
    let drawable: UInt
    func rows() -> String {
        let n = current.info.count
        let ids = [0, 1, n / 4, n / 2 - 1, n / 2, n - 1, n / 10, n * 3 / 4]
        let samples = output.contents().assumingMemoryBound(to: SIMD4<Float>.self)
        let items = current.points.contents().assumingMemoryBound(to: UInt32.self)
        let latest = current.motion.contents().assumingMemoryBound(to: UInt32.self)
        let old = pair.motion.contents().assumingMemoryBound(to: UInt32.self)
        let bodies = pair.points.contents().assumingMemoryBound(to: UInt32.self)
        var rows = ""
        for (k, slot) in ids.enumerated() {
            let shown = samples[k]
            let word = items[slot]
            let alive = (word >> 27) & 7 != 0
            let visible = word >> 31 == 1
            let nowContinuous = latest[slot] >> 31 == 1
            let selectedPair = info.prior && nowContinuous && alive && visible && shown.w < 1.5
            let a = selectedPair ? old[slot] : latest[slot]
            let b = selectedPair ? bodies[slot] : word
            let continuous = nowContinuous && (a >> 31 == 1) && shown.w < 0.5
            let reason: String
            if !alive {
                reason = "dead"
            } else if !visible {
                reason = "hidden"
            } else if shown.w > 0.5 {
                reason = "fog"
            } else if !continuous {
                reason = "break"
            } else {
                reason = info.reason
            }
            let x = b & 4095
            let y = (b >> 12) & 4095
            let sx = (shown.x + 0.5 - center.x) * zoom + width / 2
            let sy = (shown.y + 0.5 - center.y) * zoom + height / 2
            let inView = alive && visible && sx >= 0 && sy >= 0 && sx < width && sy < height
            let t = selectedPair ? pair.info : current.info
            rows +=
                "\(frame),\(drawable),\(t.scene),\(t.generation),\(t.tick),\(slot),\(current.info.probeGenerations[k]),"
            rows +=
                "\(alive ? 1:0),\(visible ? 1:0),\(continuous ? 1:0),\(info.alpha),\(a & 4095),\((a>>12)&4095),\(x),\(y),"
            rows += "\(shown.x),\(shown.y),\(shown.z),\(reason),\(t.previousTick),\(t.previousNS),\(t.timeNS),"
            rows +=
                "\(Int(info.cursor)),\(Int(info.target)),\(current.info.tick),\(center.x),\(center.y),\(scale),\(zoom),\(sx),\(sy),\(inView ? 1:0)\n"
        }
        return rows
    }
}
