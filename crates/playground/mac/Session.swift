import Cocoa
import MetalKit

typealias Info = [String: Any]
func clockNS() -> UInt64 { DispatchTime.now().uptimeNanoseconds }
func problem(_ message: String) -> NSError {
    NSError(domain: "SimivoPlayground", code: 1, userInfo: [NSLocalizedDescriptionKey: message])
}
func json(_ obj: Any) throws -> Data {
    try JSONSerialization.data(withJSONObject: obj, options: [.sortedKeys, .withoutEscapingSlashes])
}
func num(_ i: Int) -> String { i.formatted(.number.locale(Locale(identifier: "en_US"))) }
func fmt(_ n: Double, _ digits: Int = 1) -> String {
    String(format: "%.*f", locale: Locale(identifier: "en_US_POSIX"), digits, n)
}
struct Scenario {
    var scene = "city"
    var count = 10_000
    var dense = false
    var battle: Bool { scene == "battle" }
    var city: Bool { scene == "city" }
    var evacuation: Bool { scene == "evacuation" }
    var extent: CGFloat { city ? 3200 : 2048 }
    var sizes: [Int] {
        battle ? [2000, 10000, 50000] : (evacuation ? [240, 1200, 4800] : [10000, 100000, 1_000_000])
    }
    var heading: String {
        city ? "城市交通" : (battle ? (dense ? "密集会战" : "分散会战") : (evacuation ? "疏散救援" : "指令沙盒"))
    }
    var index: Int { city ? 0 : (battle ? 1 : (evacuation ? 3 : 2)) }
}

struct Options {
    var scenario = Scenario()
    var folder: URL?
    var smoke = false
    var exercise = false
    var motion = false
    var raw = false
    var speed = 1.0
    var automatedInput: Bool { smoke || exercise }
    var frames = 421
    var automatic: Bool { folder != nil }
    init(_ argv: [String]) throws {
        var it = argv.dropFirst().makeIterator()
        var count: Int?
        while let arg = it.next() {
            switch arg {
            case "--smoke", "--benchmark", "--motion", "--exercise":
                guard let path = it.next(), folder == nil, !path.isEmpty, !path.hasPrefix("-") else {
                    throw problem("需要新的输出目录")
                }
                folder = URL(fileURLWithPath: path, isDirectory: true).standardizedFileURL
                smoke = arg == "--smoke"
                exercise = arg == "--exercise"
                motion = arg == "--motion"
            case "--raw": raw = true
            case "--speed":
                guard let value = Double(it.next() ?? ""), [0.25, 0.5, 1, 2, 4].contains(value) else {
                    throw problem("倍率无效")
                }
                speed = value
            case "--scene":
                guard let name = it.next(), ["city", "battle", "sandbox", "evacuation"].contains(name) else {
                    throw problem("场景无效")
                }
                scenario.scene = name
            case "--dense": scenario.dense = true
            case "--count":
                guard let n = Int(it.next() ?? "") else { throw problem("缺少单位总数") }
                count = n
            case "--frames":
                guard let n = Int(it.next() ?? ""), (120...100000).contains(n) else {
                    throw problem("帧数应在 120…100000 之间")
                }
                frames = n
            default:
                if arg.range(of: "^-psn_[0-9]+_[0-9]+$", options: .regularExpression) == nil {
                    throw problem("未知参数 \(arg)")
                }
            }
        }
        scenario.count = count ?? scenario.sizes[0]
        let n = scenario.count
        let valid =
            scenario.battle
            ? (32...50000).contains(n) && n % 2 == 0
            : (scenario.evacuation
                ? (6...12000).contains(n) : ((scenario.city ? 4096 : 1)...1_000_000).contains(n))
        guard valid else { throw problem("单位总数超出场景范围") }
        if motion && n < 32 { throw problem("轨迹采样至少需要 32 个单位") }
        if automatedInput && frames < 240 { throw problem("交互检查至少需要 240 帧") }
        if !automatedInput && automatic && frames < 361 { throw problem("稳态测量至少需要 361 帧") }
    }
}

final class Trace {
    let folder: URL
    private let events: FileHandle
    private let records: FileHandle
    private let display: FileHandle
    private let times: FileHandle
    private let motionLog: FileHandle?
    init(_ folder: URL, motion: Bool) throws {
        self.folder = folder
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: false)
        func output(_ name: String) throws -> FileHandle {
            let file = folder.appendingPathComponent(name)
            try Data().write(to: file, options: .withoutOverwriting)
            return try FileHandle(forWritingTo: file)
        }
        events = try output("events.jsonl")
        records = try output("frames.csv")
        display = try output("presented.csv")
        times = try output("gpu.csv")
        motionLog = motion ? try output("motion.csv") : nil
        if let f = motionLog {
            line(
                f,
                "frame,drawable_id,scene,generation,tick,slot,actor_generation,alive,visible,continuous,alpha,prev_x,prev_y,x,y,draw_x,draw_y,angle,reason,previous_tick,previous_ns,time_ns,render_ns,target_ns,latest_tick,center_x,center_y,scale,px_zoom,screen_x,screen_y,in_view"
            )
        }
        line(
            records,
            "frame,submit_ns,scene,count,generation,tick,steps,dropped,speed,paused,sim_ns,selected,queued,jam,engaged_a,engaged_b,projectiles,impacts,state_hash,visible,key,drawable_id,pending_ns,dropped_total,in_flight,sim_clock_ns,from_tick,to_tick,alpha,render_ns,target_ns,reason,request_id,apply_ns,pack_ns,cursor_state"
        )
        line(display, "frame,drawable_id,presented_ns,callback_ns")
        line(times, "frame,gpu_ns,status")
    }
    func line(_ f: FileHandle, _ s: String) { f.write(Data((s + "\n").utf8)) }
    func event(_ item: Info) {
        guard let data = try? json(item) else { return }
        events.write(data + Data([10]))
    }
    func motionRows(_ rows: String) { motionLog?.write(Data(rows.utf8)) }
    func frame(_ row: String) { line(records, row) }
    func present(_ row: String) { line(display, row) }
    func gpu(_ row: String) { line(times, row) }
    func file(_ name: String, _ values: Info) throws {
        try json(values).write(to: folder.appendingPathComponent(name), options: .withoutOverwriting)
    }
    func close() {
        try? motionLog?.synchronize()
        try? motionLog?.close()
        for f in [events, records, display, times] {
            try? f.synchronize()
            try? f.close()
        }
    }
}

struct MediaCue: Decodable {
    let voice: UInt64
    let bus: String
    let clip: String
    let freqHz: Int
    let durationMs: Int
    let gain: Double
    let pitch: Double
    let tick: Int
}

struct MediaFeedback: Decodable {
    let generation: Int
    let scene: String
    let assetsLoaded: Int
    let assetsUnloadedTotal: Int
    let activeAnimations: Int
    let activeVoices: Int
    let eventTriggered: Int
    let scheduledVoice: Int
    let renderedPcmFrames: Int
    let deviceOutputVoices: Int
    let suppressedTotal: Int
    let stolenTotal: Int
    let degraded: Bool
    let pulseLevel: Double
    let alertLevel: Double
    let animEventsThisStep: Int
    let digest: String
    let cues: [MediaCue]
}

struct Frame: Decodable {
    let wire, snapshotVersion, sceneID, previousTick, previousNS, timeNS, applyNS, packNS: Int
    let probeGenerations: [UInt32]
    let visibleEnemies: Int
    let impactRuns: [[Int]]
    let tick, generation, steps, simNS, count, selected, selectedVehicles, queued, moving, arrived: Int
    let extent: CGFloat
    let hash, scene: String
    let dense, jam: Bool
    let engaged, alive: [Int]
    let markers, population, field, bullets, hits: Int
    let enemy: [CGFloat]?
    let media: MediaFeedback?
}
struct Packet {
    let info: Frame
    let raw: Info
    let points, motion, field: MTLBuffer
}

final class Host {
    let process = Process()
    private let request = Pipe()
    private let response = Pipe()
    private let device: MTLDevice
    private let queue = DispatchQueue(label: "live.simivo.playground.scene", qos: .userInitiated)
    init(_ gpu: MTLDevice) throws {
        device = gpu
        guard let path = Bundle.main.url(forAuxiliaryExecutable: "simivo-playground") else {
            throw problem("缺少随应用附带的 simivo-playground")
        }
        process.executableURL = path
        process.standardInput = request
        process.standardOutput = response
        try process.run()
    }
    private func receive(_ ptr: UnsafeMutableRawPointer, _ len: Int) throws {
        let fd = response.fileHandleForReading.fileDescriptor
        var offset = 0
        while offset < len {
            let n = Darwin.read(fd, ptr.advanced(by: offset), len - offset)
            if n < 0 && errno == EINTR { continue }
            guard n > 0 else { throw problem("场景进程已停止，或快照不完整") }
            offset += n
        }
    }
    func update(_ params: Info, then: @escaping (Result<Packet, Error>) -> Void) {
        queue.async { [self] in
            let result = Result<Packet, Error> {
                try request.fileHandleForWriting.write(contentsOf: try json(params) + Data([10]))
                var length: UInt32 = 0
                try receive(&length, 4)
                guard length > 0 && length <= 8_388_608 else { throw problem("快照头长度无效") }
                var bytes = Data(count: Int(length))
                try bytes.withUnsafeMutableBytes { try receive($0.baseAddress!, Int(length)) }
                let info = try JSONDecoder().decode(Frame.self, from: bytes)
                guard let raw = try JSONSerialization.jsonObject(with: bytes) as? Info,
                    info.wire == 2, info.snapshotVersion == 1, info.probeGenerations.count == 8,
                    info.count > 0, info.markers >= info.count, info.hits >= 0, info.bullets >= 0,
                    info.hits <= info.markers - info.count, info.bullets == info.markers - info.count - info.hits,
                    info.markers <= 8_000_000,
                    info.field == (info.scene == "city" ? 10000 : (info.scene == "battle" || info.scene == "evacuation") ? 16384 : 0),
                    info.previousTick == max(0, info.tick - 1), info.tick >= 0, info.tick <= Int.max / 20_000_000,
                    info.timeNS == info.tick * 20_000_000, info.previousNS == info.previousTick * 20_000_000,
                    let motion = device.makeBuffer(length: max(4, info.markers * 4), options: .storageModeShared),
                    let points = device.makeBuffer(length: max(4, info.markers * 4), options: .storageModeShared),
                    let field = device.makeBuffer(length: max(4, info.field), options: .storageModeShared)
                else { throw problem("创建 Metal 快照失败") }
                try receive(points.contents(), info.markers * 4)
                try receive(motion.contents(), info.markers * 4)
                try receive(field.contents(), info.field)
                return Packet(info: info, raw: raw, points: points, motion: motion, field: field)
            }
            DispatchQueue.main.async { then(result) }
        }
    }
    func stop() {
        try? request.fileHandleForWriting.close()
        if process.isRunning { process.terminate() }
    }
}

struct Camera {
    var size: CGSize = .zero
    var center = CGPoint.zero
    var extent: CGFloat = 3200
    var zoom: CGFloat = 1
    var fit: CGFloat { max(0.01, (min(size.width, size.height) - 36) / extent) }
    var mid: CGPoint { CGPoint(x: size.width / 2, y: size.height / 2) }
    func world(_ p: CGPoint) -> CGPoint {
        CGPoint(x: center.x + (p.x - mid.x) / zoom, y: center.y + (p.y - mid.y) / zoom)
    }
    func screen(_ p: CGPoint) -> CGPoint {
        CGPoint(x: mid.x + (p.x - center.x) * zoom, y: mid.y + (p.y - center.y) * zoom)
    }
    func clipped(_ point: CGPoint) -> [CGFloat] {
        let p = world(point)
        return [p.x, p.y].map { min(max($0, 0), extent - 0.001) }
    }
    mutating func reset(_ worldSize: CGFloat, whole: Bool = false) {
        extent = worldSize
        center = CGPoint(x: extent / 2, y: extent / 2)
        zoom = whole ? fit : max(fit, max(size.width, size.height) / extent)
    }
    mutating func pan(_ dx: CGFloat, _ dy: CGFloat) {
        func clamp(_ v: CGFloat, _ span: CGFloat) -> CGFloat {
            let margin = min(span / 2 / zoom, extent / 2)
            return max(margin, min(extent - margin, v))
        }
        center = CGPoint(x: clamp(center.x + dx / zoom, size.width), y: clamp(center.y + dy / zoom, size.height))
    }
    mutating func scale(_ factor: CGFloat, at p: CGPoint) {
        let anchor = world(p)
        zoom = max(fit, min(12, zoom * factor))
        let after = screen(anchor)
        pan(after.x - p.x, after.y - p.y)
    }
    var summary: [String: Any] {
        ["x": center.x, "y": center.y, "zoom": zoom, "width": size.width, "height": size.height, "extent": extent]
    }
}
