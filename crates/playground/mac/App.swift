import Cocoa
import MetalKit
import QuartzCore

final class PlayWindow: NSWindow {
    weak var controller: Playground?
    override func sendEvent(_ event: NSEvent) {
        // Chrome and map share one flipped logical coordinate system.
        if let v = controller, v.handle(event) { return }
        super.sendEvent(event)
    }
}

func resident(_ pid: Int32) -> UInt64 {
    var value = proc_taskinfo()
    let bytes = Int32(MemoryLayout<proc_taskinfo>.size)
    guard proc_pidinfo(pid, PROC_PIDTASKINFO, 0, &value, bytes) == bytes else { return 0 }
    return value.pti_resident_size
}

final class Playground: NSView, MTKViewDelegate {
    override var isFlipped: Bool { true }
    let options: Options
    let renderer: Renderer
    let host: Host
    let mediaAudio: MediaAudio
    let trace: Trace?
    var config: Scenario
    var packet: Packet?
    var camera = Camera()
    var prior: Packet?
    var clock = MotionClock()
    var smoothing = true
    var audioMuted = false
    var reserved = 0, requestID = 0, displayedRequest = 0
    var arrivals: [Int: UInt64] = [:]
    var feedbackReady: [Int] = []
    var inputMs: Double = 0
    var flashes: [Flash] = []
    var pauseAfterFlight = false
    var retired = RetirementLedger()
    var speed: Double = 1
    var speedLabel: String { "\(fmt(speed,speed<0.5 ? 2:speed<1 ? 1:0))×" }
    var paused = false, health = true, fog = true
    var formation = "box"
    var feedback = "框选地图上的单位", feedbackError = false
    var presentHz = 0.0, interval = 0.0, rate = 0.0, simMs = 0.0, gpuMs = 0.0, rss = 0.0
    var history: [Double] = []
    var presentTimes: [Double] = []
    var frameID = 0, presentationCount = 0, gpuCount = 0, invalidPresents = 0, drawableMisses = 0
    var startNS: UInt64 = 0, lastWall: UInt64 = 0, lastHUD: UInt64 = 0, lastMemory: UInt64 = 0,
        speedStart: UInt64 = 0
    var startTick = 0, lastDrawTick = 0
    var debt: Double = 0, dropped = 0, singles = 0
    var pending: [Info] = []
    var sequence = 0, epochID = 0
    var inFlight = false, needsReset = true, ending = false, failed = false, ready = false
    var drag: (CGPoint, CGPoint)?
    var panOrigin: CGPoint?
    var pressed: String?
    var keys = Set<String>()
    var ping: (CGPoint, UInt64, Bool)?
    var captured = Set<String>()
    init(options: Options) throws {
        self.options = options
        config = options.scenario
        trace = try options.folder.map { try Trace($0, motion: options.motion) }
        let r = try Renderer(allowReadback: options.smoke)
        renderer = r
        host = try Host(r.device)
        mediaAudio = MediaAudio(allowHardwareOutput: !(options.automatic && !options.automatedInput))
        super.init(frame: NSRect(x: 0, y: 0, width: 1180, height: 762))
        smoothing = !options.raw
        speed = options.speed
        wantsLayer = true
        addSubview(renderer.view)
        renderer.view.delegate = self
        layoutCamera()
    }
    required init?(coder: NSCoder) { fatalError("programmatic UI") }
    override func layout() {
        super.layout()
        layoutCamera()
    }
    func layoutCamera() {
        if mapRect.width < 1 || mapRect.height < 1 { return }
        let wasFit = camera.zoom <= camera.fit + 0.0001
        let first = camera.size == .zero
        camera.size = mapRect.size
        if first {
            camera.reset(config.extent)
        } else if wasFit {
            camera.reset(config.extent, whole: true)
        } else {
            camera.zoom = max(camera.fit, camera.zoom)
            camera.pan(0, 0)
        }
        renderer.view.frame = mapRect
    }
    func start() {
        startNS = clockNS()
        renderer.followDisplay(window?.screen)
        renderer.view.isPaused = false
        updateHost()
        if options.automatic {
            let timeout = max(60, Double(options.frames) / 5.0)
            DispatchQueue.main.asyncAfter(deadline: .now() + timeout) { [weak self] in
                guard let s = self, !s.ending else { return }
                s.fail(problem("窗口呈现超时"))
            }
        }
    }

    func updateHost() {
        guard !inFlight && !ending else { return }
        let initWorld = needsReset
        let ticks = initWorld ? 0 : (paused ? min(singles, 8) : min(8, Int(debt / 20_000_000)))
        if !initWorld && ticks == 0 && pending.isEmpty { return }
        let before = debt
        requestID += 1
        let reqID = requestID
        reserved = ticks
        let sent = clockNS()
        if paused { singles -= ticks } else if !initWorld { debt -= Double(ticks) * 20_000_000 }
        let payload = Array(pending.prefix(128))
        let req: Info = [
            "scene": config.scene, "count": config.count, "dense": config.dense, "reset": initWorld,
            "wire": 2, "steps": ticks, "commands": payload,
        ]
        if trace != nil {
            record(
                "dispatch",
                [
                    "request_id": reqID, "before_ns": UInt64(before), "after_ns": UInt64(debt),
                    "requested_steps": ticks, "sent_ns": sent, "commands": payload.map { $0["id"] ?? 0 },
                ])
        }
        pending.removeFirst(payload.count)
        let mark = epochID
        inFlight = true
        needsReset = false
        host.update(req) { [weak self] result in
            guard let s = self else { return }
            s.inFlight = false
            s.reserved = 0
            if s.ending { return }
            if s.epochID != mark {
                s.record("superseded-response", ["request_id": reqID, "old_epoch": mark, "steps": ticks])
                s.updateHost()
                return
            }
            do {
                let current = try result.get()
                let v = current.info
                guard v.scene == s.config.scene, v.sceneID == s.config.index + 1, v.count == s.config.count,
                    v.steps == ticks
                else {
                    throw problem("快照与请求不匹配")
                }
                if initWorld {
                    guard v.tick == 0 && v.selected == 0 else { throw problem("切换时未清空旧场景") }
                    s.lastWall = clockNS()
                    s.startTick = 0
                    s.speedStart = s.lastWall
                    s.lastDrawTick = 0
                    s.simMs = 0
                    s.rate = 0
                    s.record(
                        "world-ready",
                        [
                            "generation": v.generation, "scene": v.scene, "count": v.count, "tick": v.tick,
                            "vehicles": v.scene == "city" ? v.count / 10 : 0,
                            "pedestrians": v.scene == "city" ? v.count - v.count / 10 : 0,
                            "selected": v.selected, "jam": v.jam, "queued": v.queued, "hash": v.hash,
                        ])
                }
                if let old = s.packet {
                    guard v.generation == old.info.generation && v.tick == old.info.tick + ticks else {
                        throw problem("跨世界或乱序快照")
                    }
                    if ticks > 0 { s.prior = old.info.tick == v.previousTick ? old : nil }
                }
                s.packet = current
                if let m = v.media, !m.cues.isEmpty {
                    s.mediaAudio.play(cues: m.cues, generation: v.generation)
                    if s.trace != nil && s.options.automatedInput {
                        let audio = s.mediaAudio.snapshot()
                        s.record(
                            "media-audio",
                            [
                                "generation": v.generation,
                                "tick": v.tick,
                                "scene": v.scene,
                                "cues": m.cues.count,
                                "eventTriggered": m.eventTriggered,
                                "scheduledVoice": m.scheduledVoice,
                                "renderedPcmFrames": m.renderedPcmFrames,
                                "suppressedTotal": m.suppressedTotal,
                                "hostDeviceOutputVoices": m.deviceOutputVoices,
                                "clientDeviceAvailable": audio.deviceAvailable,
                                "clientEngineRunning": audio.engineRunning,
                                "clientDegradedNoDevice": audio.degradedNoDevice,
                                "clientDeviceOutputVoices": audio.deviceOutputVoices,
                                "clientMuted": audio.muted,
                                "clientReason": audio.reason,
                            ])
                    }
                }
                if v.hits > 0 {
                    guard v.scene == "battle", v.steps > 0,
                        v.impactRuns.reduce(0, { $0 + ($1.last ?? 0) }) == v.hits,
                        v.impactRuns.allSatisfy({
                            $0.count == 3 && $0[0] > v.tick - v.steps && $0[0] <= v.tick && $0[1] >= 0 && $0[2] > 0
                        })
                    else { throw problem("命中事件索引异常") }
                    s.flashes.append(Flash(packet: current, born: clockNS()))
                }
                if s.pauseAfterFlight {
                    s.pauseAfterFlight = false
                    s.record("pause-boundary", ["committed": v.tick])
                }
                s.displayedRequest = reqID
                if s.trace != nil {
                    s.record(
                        "published",
                        [
                            "request_id": reqID, "sent_ns": sent, "applyNS": v.applyNS, "simNS": v.simNS,
                            "packNS": v.packNS,
                            "wire": v.wire, "snapshotVersion": v.snapshotVersion, "sceneID": v.sceneID,
                            "previousNS": v.previousNS, "timeNS": v.timeNS, "hits": v.hits,
                            "impactFirst": current.raw["impactFirst"] ?? NSNull(),
                            "impactLast": current.raw["impactLast"] ?? NSNull(),
                            "impactRuns": v.impactRuns,
                        ])
                }
                s.renderer.view.isHidden = false
                if ticks > 0 { s.simMs = Double(v.simNS) / Double(ticks) / 1e6 }
                for receipt in current.raw["receipts"] as? [Info] ?? [] { s.received(receipt) }
            } catch { s.fail(error) }
        }
    }
    func record(_ kind: String, _ extra: Info = [:]) {
        guard let trace else { return }
        let snap = packet?.info
        var entry: Info = [
            "kind": kind, "frame": frameID, "ns": clockNS(), "scene": config.scene, "epoch": epochID,
            "tick": snap?.tick ?? -1, "camera": camera.summary, "paused": paused,
            "selected": snap?.selected ?? 0, "speed": speed, "generation": snap?.generation ?? -1,
            "fog": fog, "health": health, "formation": formation,
        ]
        entry.merge(extra) { _, b in b }
        trace.event(entry)
    }
    func received(_ receipt: Info) {
        var log = receipt
        if let snap = packet, let receiptHash = receipt["selectedHash"] as? String,
            let currentHash = snap.raw["selectionHash"] as? String, receiptHash == currentHash
        {
            log["selectedVehicles"] = snap.info.selectedVehicles
        }
        record("receipt", log)
        if let id = receipt["id"] as? Int, arrivals[id] != nil { feedbackReady.append(id) }
        let action = receipt["action"] as? String ?? ""
        let count = receipt["affected"] as? Int ?? 0
        feedbackError = receipt["ok"] as? Bool != true
        if feedbackError {
            feedback = action == "attack" ? "目标不可见或已失效" : "指令不适用于当前场景"
        } else {
            switch action {
            case "move":
                feedback =
                    config.evacuation
                    ? (count > 0 ? "已派遣 \(num(count)) 名救援人员" : "请先框选救援队")
                    : (count > 0 ? "已派遣 \(num(count)) 个单位" : "请先选择可移动单位")
            case "attack": feedback = count > 0 ? "\(num(count)) 个单位收到攻击指令" : "请先选择己方单位"
            case "jam":
                feedback =
                    config.evacuation
                    ? (packet?.info.jam == true ? "余震已触发：新增塌方与烟雾" : "险情趋稳：加速清障疏散")
                    : (packet?.info.jam == true ? "正在限制路口通行" : "已恢复常规通行")
            case "clear": feedback = "已清空选择"
            case "select":
                feedback =
                    config.evacuation
                    ? (count == 0 ? "框内没有救援人员" : "已选择 \(num(count)) 名救援人员")
                    : (count == 0 ? "框内没有可选单位" : "已选择 \(num(count)) 个单位")
            default: feedback = "队形已更新"
            }
        }
        needsDisplay = true
    }
    func load(_ scene: Scenario) {
        let oldDebt = debt
        let oldReserved = reserved
        let oldSkipped = dropped
        // Do not clear inFlight here: the stale response still owns the pipe.
        retired.settle(debt: &debt, reserved: &reserved, skipped: &dropped)
        record(
            packet == nil ? "replace-pending-reset" : "retire",
            [
                "pending_ns": UInt64(oldDebt), "in_flight": oldReserved, "dropped": oldSkipped,
                "dropped_total": retired.dropped, "retired_in_flight_steps": retired.inFlightSteps,
                "retired_pending_ns": UInt64(retired.pendingNS),
                "retired_outstanding_ns": UInt64(retired.outstandingNS),
                "unpresented": arrivals.keys.sorted(),
            ])
        flashes = []
        pauseAfterFlight = false
        arrivals.removeAll()
        feedbackReady.removeAll()
        inputMs = 0
        prior = nil
        clock = MotionClock()
        mediaAudio.resetGeneration(epochID + 1)
        epochID += 1
        config = scene
        needsReset = true
        packet = nil
        pending.removeAll()
        paused = false
        speed = 1
        singles = 0
        lastWall = 0
        lastDrawTick = 0
        drag = nil
        panOrigin = nil
        keys.removeAll()
        ping = nil
        formation = "box"
        fog = true
        health = true
        camera.reset(scene.extent)
        feedback = "已切换至" + config.heading
        feedbackError = false
        rate = 0
        simMs = 0
        history = []
        presentTimes = []
        interval = 0
        presentHz = 0
        renderer.view.isHidden = true
        needsDisplay = true
        updateHost()
    }
    func changePause(_ value: Bool) {
        paused = value
        if value {
            pauseAfterFlight = reserved > 0
            record("pause-request", ["pending_ns": UInt64(debt), "in_flight": reserved])
            if !pauseAfterFlight { record("pause-boundary", ["committed": packet?.info.tick ?? 0]) }
        } else {
            pauseAfterFlight = false
        }
        debt = 0
        lastWall = clockNS()
        speedStart = lastWall
        startTick = packet?.info.tick ?? 0
        rate = 0
        if !value { singles = 0 }
    }
    func fail(_ error: Error) {
        if failed { return }
        failed = true
        FileHandle.standardError.write(Data((error.localizedDescription + "\n").utf8))
        record("failure", ["message": error.localizedDescription])
        if !options.automatic {
            let alert = NSAlert(error: error)
            alert.runModal()
        }
        stop(1)
    }
    func stop(_ code: Int32) {
        ending = true
        renderer.view.isPaused = true
        mediaAudio.stop()
        host.stop()
        trace?.close()
        if options.automatic { exit(code) }
        NSApp.terminate(nil)
    }
    func finishIfReady(_ force: Bool = false) {
        guard ending && (force || (presentationCount >= frameID && gpuCount >= frameID)) else { return }
        mediaAudio.drain(timeoutMs: 100)
        let audioSnap = mediaAudio.snapshot()
        var mediaAudioInfo: Info = [
            "clientDeviceAvailable": audioSnap.deviceAvailable,
            "clientEngineRunning": audioSnap.engineRunning,
            "clientDegradedNoDevice": audioSnap.degradedNoDevice,
            "clientMuted": audioSnap.muted,
            "clientCuesReceived": audioSnap.cuesReceived,
            "clientDeviceOutputVoices": audioSnap.deviceOutputVoices,
            "clientMutedSkips": audioSnap.mutedSkips,
            "clientReason": audioSnap.reason,
        ]
        if let m = packet?.info.media {
            let hostMedia: Info = [
                "generation": m.generation,
                "scene": m.scene,
                "assetsLoaded": m.assetsLoaded,
                "assetsUnloadedTotal": m.assetsUnloadedTotal,
                "activeAnimations": m.activeAnimations,
                "activeVoices": m.activeVoices,
                "eventTriggered": m.eventTriggered,
                "scheduledVoice": m.scheduledVoice,
                "renderedPcmFrames": m.renderedPcmFrames,
                "deviceOutputVoices": m.deviceOutputVoices,
                "suppressedTotal": m.suppressedTotal,
                "stolenTotal": m.stolenTotal,
                "degraded": m.degraded,
                "pulseLevel": m.pulseLevel.isFinite ? m.pulseLevel : 0.0,
                "alertLevel": m.alertLevel.isFinite ? m.alertLevel : 0.0,
                "animEventsThisStep": m.animEventsThisStep,
                "digest": m.digest,
            ]
            mediaAudioInfo["host"] = hostMedia
        }
        var result: Info = [
            "submissions": frameID, "presented": presentationCount - invalidPresents,
            "callbacks": presentationCount, "invalidPresent": invalidPresents, "gpuCompleted": gpuCount,
            "missingDrawables": drawableMisses, "simTick": packet?.info.tick ?? 0, "dropped": dropped,
            "dropped_total": retired.dropped + dropped, "input_pending": arrivals.keys.sorted(),
            "elapsedNS": clockNS() - startNS, "captured": Array(captured).sorted(),
            "mediaAudio": mediaAudioInfo,
        ]
        let incomplete = force && (presentationCount < frameID || gpuCount < frameID)
        result["status"] = incomplete ? "incomplete" : (failed ? "failed" : "complete")
        result["retired_pending_ns"] = UInt64(retired.pendingNS)
        result["retired_in_flight_steps"] = retired.inFlightSteps
        result["retired_outstanding_ns"] = UInt64(retired.outstandingNS)
        result["in_flight"] = reserved
        result["pending_ns"] = UInt64(debt)
        if incomplete { failed = true }
        do { try trace?.file("result.json", result) } catch {
            fail(error)
            return
        }
        print(
            "SIMIVO \(frameID) submissions, \(presentationCount-invalidPresents) valid presentations; \(gpuCount) GPU completions"
        )
        stop(failed ? 1 : 0)
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}
    func draw(in view: MTKView) {
        guard !ending else { return }
        autoreleasepool { render(in: view) }
    }
    func render(in view: MTKView) {
        guard let snap = packet, let window else {
            updateHost()
            return
        }
        view.isHidden = false
        let v = snap.info
        let now = clockNS()
        let dt = lastWall == 0 ? 0 : Double(now - lastWall)
        lastWall = now
        var skipped = false
        if !paused {
            debt += dt * speed
            let extra = max(0, Int(debt / 20_000_000) - 8)
            skipped = extra > 0
            dropped += extra
            debt -= Double(extra) * 20_000_000
        }
        let dx = (keys.contains("d") ? 1.0 : 0) - (keys.contains("a") ? 1.0 : 0)
        let dy = (keys.contains("s") ? 1.0 : 0) - (keys.contains("w") ? 1.0 : 0)
        if drag == nil && (dx != 0 || dy != 0) {
            let delta = 440 * min(0.1, dt / 1e9) / hypot(dx, dy)
            camera.pan(dx * delta, dy * delta)
        }
        if now - speedStart >= 500_000_000 {
            rate = Double(v.tick - startTick) * 1e9 / Double(now - speedStart)
            startTick = v.tick
            speedStart = now
        }
        if now - lastMemory >= 1_000_000_000 {
            lastMemory = now
            let app = resident(getpid())
            let engine = resident(host.process.processIdentifier)
            rss = (app == 0 || engine == 0) ? 0 : Double(app + engine) / 1_048_576
        }
        if now - lastHUD > 100_000_000 {
            lastHUD = now
            needsDisplay = true
        }
        let pix = view.drawableSize
        guard pix.width > 0 && pix.height > 0 else { return }
        let sc = pix.width / view.bounds.width
        var rect = SIMD4<Float>(repeating: 0)
        if let (a, b) = drag {
            rect = SIMD4(
                Float((a.x + b.x) * sc / 2), Float((a.y + b.y) * sc / 2), Float(abs(a.x - b.x) * sc / 2),
                Float(abs(a.y - b.y) * sc / 2))
        }
        var hit = SIMD4<Float>(repeating: 0)
        if let (pt, time, attack) = ping, now >= time, now - time < 850_000_000 {
            let point = camera.screen(pt)
            hit = SIMD4(
                Float(point.x * sc), Float(point.y * sc), 1 - Float(now - time) / 850_000_000, attack ? 1 : 0)
        }
        let phase = clock.project(
            generation: v.generation, tick: v.tick, debt: debt, reserved: reserved,
            speed: speed, canUsePrior: prior?.info.tick == v.previousTick, paused: paused, smoothing: smoothing,
            jumped: skipped, reserveNS: config.city && config.count >= 500000 ? 32_000_000 : 20_000_000,
            displayHz: view.preferredFramesPerSecond)
        let pair = phase.prior ? (prior ?? snap) : snap
        let receipts = feedbackReady
        let u = MapUniform(
            center: SIMD2(Float(camera.center.x), Float(camera.center.y)),
            viewport: SIMD2(Float(pix.width), Float(pix.height)), zoom: Float(camera.zoom * sc),
            scale: Float(sc), extent: Float(camera.extent), mode: Float(config.index),
            fog: fog ? 1 : 0, health: health ? 1 : 0, crowd: v.count >= 100000 ? 1 : 0,
            jam: v.jam ? 1 : 0, box: rect, ping: hit, alpha: phase.alpha, slots: UInt32(v.count),
            trace: options.motion ? 1 : 0, dense: v.dense ? 1 : 0,
            ack: SIMD4(receipts.isEmpty ? 0 : 1, feedbackError ? 1 : 0, 0, 0))
        let capture = options.smoke && needsCapture(v)
        let waiting = reserved
        let backlog = debt
        // Issue work before the potentially blocking drawable acquisition.
        let prefetch = !options.automatedInput && (!options.automatic || frameID + 1 < options.frames)
        if prefetch { updateHost() }
        flashes.removeAll { $0.drawn && now - $0.born >= 85_000_000 }
        guard let submit = renderer.prepare(snap, pair: pair, u, capture: capture, flashes: flashes, now: now)
        else {
            drawableMisses += 1
            updateHost()
            return
        }
        for i in flashes.indices { flashes[i].drawn = true }
        let buffer = submit.buffer
        let drawable = submit.drawable
        if !ready {
            ready = true
            let source =
                options.smoke
                ? "NSWindow.sendEvent/local"
                : (options.exercise
                    ? "NSWindow.sendEvent/local/no-capture" : (options.automatic ? "none" : "window"))
            let meta: Info = [
                "pid": getpid(), "enginePid": host.process.processIdentifier,
                "version": Bundle.main.object(forInfoDictionaryKey: "CFBundleVersion") ?? "unknown",
                "wire": v.wire, "snapshotVersion": v.snapshotVersion, "motionProbe": options.motion,
                "smoothing": smoothing, "speed": speed,
                "probeSource": "Metal probe buffer consumed by vertices; world units, rounded down on wire",
                "source": Bundle.main.object(forInfoDictionaryKey: "SimivoSource") ?? "unknown",
                "scene": v.scene, "count": v.count, "dense": v.dense, "input": source, "fixedStepNS": 20_000_000,
                "device": renderer.device.name, "backend": "Metal", "scale": sc, "width": pix.width,
                "height": pix.height,
                "windowWidth": bounds.width, "windowHeight": bounds.height, "windowID": window.windowNumber,
                "visible": window.occlusionState.contains(.visible), "key": window.isKeyWindow,
                "active": NSApp.isActive,
                "screenMaxHz": window.screen?.maximumFramesPerSecond ?? 0,
                "targetFPS": view.preferredFramesPerSecond,
                "framebufferOnly": view.framebufferOnly,
                "presentationClock": "CAMetalDrawable.presentedTime * 1e9",
                "submitClock": "DispatchTime.uptimeNanoseconds", "requestedFrames": options.frames,
            ]
            do { try trace?.file("meta.json", meta) } catch {
                fail(error)
                return
            }
        }
        frameID += 1
        let id = frameID
        let did = drawable.drawableID
        let token = epochID
        let n = v.tick - lastDrawTick
        lastDrawTick = v.tick
        let probe = submit.probe.map {
            MotionProbe(
                current: snap, pair: pair, output: $0, info: phase,
                scale: u.scale, zoom: u.zoom, center: u.center, width: u.viewport.x, height: u.viewport.y,
                frame: id, drawable: UInt(did))
        }
        if trace != nil {
            let visible = window.occlusionState.contains(.visible) ? 1 : 0
            let lead =
                "\(id),\(clockNS()),\(v.scene),\(v.count),\(v.generation),\(v.tick),\(n),\(dropped),\(speed),\(paused ? 1:0)"
            let acts =
                "\(n>0 ? v.simNS:0),\(v.selected),\(v.queued),\(v.jam ? 1:0),\(v.engaged[0]),\(v.engaged[1]),\(v.bullets),\(v.hits)"
            let clockRow =
                "\(retired.dropped+dropped),\(waiting),\(Int(phase.logical)),\(phase.previousTick),\(phase.tick),\(phase.alpha),\(Int(phase.cursor)),\(Int(phase.target)),\(phase.reason)"
            let costRow = "\(displayedRequest),\(v.applyNS),\(v.packNS),\(phase.progress)"
            trace?.frame(
                "\(lead),\(acts),\(v.hash),\(visible),\(window.isKeyWindow ? 1:0),\(did),\(UInt64(backlog)),\(clockRow),\(costRow)"
            )
        }
        drawable.addPresentedHandler { [weak self] d in
            let timestamp = d.presentedTime
            let called = clockNS()
            DispatchQueue.main.async {
                guard let s = self else { return }
                s.presentationCount += 1
                let valid = timestamp.isFinite && timestamp > 0
                if !valid { s.invalidPresents += 1 }
                s.trace?.present("\(id),\(did),\(valid ? UInt64(timestamp*1e9):0),\(called)")
                if valid && s.epochID == token {
                    let ns = UInt64(timestamp * 1e9)
                    for receiptID in receipts {
                        if let received = s.arrivals[receiptID], ns >= received {
                            s.inputMs = Double(ns - received) / 1e6
                            s.arrivals.removeValue(forKey: receiptID)
                            s.feedbackReady.removeAll { $0 == receiptID }
                            s.record(
                                "feedback",
                                [
                                    "id": receiptID, "frame": id, "drawable_id": did, "input_ns": received,
                                    "presented_ns": ns,
                                    "tick": v.tick, "input_ms": s.inputMs, "visual": "ack-stripe",
                                ])
                        }
                    }
                    if let prev = s.presentTimes.last, timestamp > prev {
                        s.interval = (timestamp - prev) * 1000
                        s.history.append(s.interval)
                        if s.history.count > 100 { s.history.removeFirst() }
                    }
                    s.presentTimes.append(timestamp)
                    if s.presentTimes.count > 45 { s.presentTimes.removeFirst() }
                    if let first = s.presentTimes.first, timestamp > first {
                        s.presentHz = Double(s.presentTimes.count - 1) / (timestamp - first)
                    }
                }
                s.finishIfReady()
            }
        }
        buffer.addCompletedHandler { [weak self] cmd in
            let elapsed = max(0, cmd.gpuEndTime - cmd.gpuStartTime)
            let status = cmd.status.rawValue
            DispatchQueue.main.async {
                guard let s = self else { return }
                s.gpuCount += 1
                s.trace?.gpu("\(id),\(UInt64(elapsed*1e9)),\(status)")
                if status != MTLCommandBufferStatus.completed.rawValue {
                    s.fail(problem("Metal 提交失败"))
                    return
                }
                if let probe { s.trace?.motionRows(probe.rows()) }
                if token == s.epochID { s.gpuMs = elapsed * 1000 }
                s.finishIfReady()
            }
        }
        buffer.present(drawable)
        buffer.commit()
        if capture {
            buffer.waitUntilCompleted()
            do { try captureFrame(submit.capture, info: v, id: id, scale: sc) } catch {
                fail(error)
                return
            }
        }
        if options.automatic && frameID >= options.frames {
            ending = true
            view.isPaused = true
            DispatchQueue.main.asyncAfter(deadline: .now() + 2) { [weak self] in self?.finishIfReady(true) }
            return
        }
        if options.automatedInput { drive() }
        if !prefetch { updateHost() }
    }
}
