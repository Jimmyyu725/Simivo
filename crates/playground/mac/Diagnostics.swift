import AppKit
import MetalKit

extension Playground {
    // No CGEvent.post or global monitor. Events go to this process's window only.
    func synthetic(_ type: NSEvent.EventType, at p: CGPoint, shift: Bool = false) {
        guard let win = window else { return }
        let flags: NSEvent.ModifierFlags = shift ? [.shift] : []
        guard
            let ev = NSEvent.mouseEvent(
                with: type, location: convert(p, to: nil), modifierFlags: flags,
                timestamp: ProcessInfo.processInfo.systemUptime, windowNumber: win.windowNumber,
                context: nil, eventNumber: frameID, clickCount: 1, pressure: 1)
        else { return }
        win.sendEvent(ev)
    }
    func key(_ text: String, _ down: Bool = true) {
        guard let win = window,
            let ev = NSEvent.keyEvent(
                with: down ? .keyDown : .keyUp, location: .zero,
                modifierFlags: [], timestamp: ProcessInfo.processInfo.systemUptime, windowNumber: win.windowNumber,
                context: nil, characters: text, charactersIgnoringModifiers: text, isARepeat: false, keyCode: 0)
        else { return }
        win.sendEvent(ev)
    }
    func click(_ name: String) {
        guard let rect = controls().first(where: { $0.name == name })?.rect else { return }
        let p = CGPoint(x: rect.midX, y: rect.midY)
        synthetic(.leftMouseDown, at: p)
        synthetic(.leftMouseUp, at: p)
    }
    func onMap(_ x: CGFloat, _ y: CGFloat) -> CGPoint {
        CGPoint(x: mapRect.minX + mapRect.width * x, y: mapRect.minY + mapRect.height * y)
    }
    func marquee(_ a: CGPoint, _ b: CGPoint) {
        synthetic(.leftMouseDown, at: a)
        synthetic(.leftMouseDragged, at: b)
        synthetic(.leftMouseUp, at: b)
    }
    func drive() {
        guard let snap = packet else { return }
        let alt = options.scenario.battle ? "city" : "battle"
        func boxSelect(_ backwards: Bool) {
            let lo: CGFloat = config.evacuation ? 0.06 : 0.14
            let hi: CGFloat = config.evacuation ? 0.94 : 0.86
            let a = onMap(lo, lo)
            let b = onMap(hi, hi)
            marquee(backwards ? b : a, backwards ? a : b)
        }
        func attack() {
            guard let e = packet?.info.enemy, e.count == 2 else {
                record("no-target")
                return
            }
            let p = camera.screen(CGPoint(x: e[0], y: e[1]))
            synthetic(.rightMouseDown, at: CGPoint(x: p.x, y: p.y + mapRect.minY), shift: true)
        }
        func command() {
            if config.battle { click("wedge") } else { click("jam") }
        }
        let stage = frameID
        if [17, 50, 60, 66, 72, 78, 84, 100, 110, 117, 135, 153, 168, 182, 200, 224, 235].contains(stage) {
            var summary: Info = ["hash": snap.info.hash, "jam": snap.info.jam, "queued": snap.info.queued]
            if let sample = snap.raw["sample"] { summary["sample"] = sample }
            record("checkpoint", summary)
        }
        switch stage {
        case 18: key(" ")
        case 24:
            let p = CGPoint(x: mapRect.width * 0.43, y: mapRect.height * 0.42)
            if let w = window,
                let raw = CGEvent(
                    scrollWheelEvent2Source: nil, units: .line, wheelCount: 1,
                    wheel1: 2, wheel2: 0, wheel3: 0)
            {
                let wp = convert(CGPoint(x: p.x, y: p.y + mapRect.minY), to: nil)
                let screen = w.convertPoint(toScreen: wp)
                raw.location = CGPoint(x: screen.x, y: (NSScreen.screens.first?.frame.height ?? 0) - screen.y)
                if let ev = NSEvent(cgEvent: raw) { w.sendEvent(ev) }
            }
        case 26: click("in")
        case 29: key("d")
        case 38: key("d", false)
        case 41: key("f")
        case 43:
            // The gutter is outside the world at full fit.
            marquee(onMap(0.001, 0.001), onMap(0.014, 0.01))
        case 45: boxSelect(false)
        case 52: boxSelect(true)
        case 61: click("step")
        case 67: command()
        case 73: synthetic(.rightMouseDown, at: onMap(0.67, 0.58))
        case 79: if config.battle { attack() }
        case 85: click("pause")
        case 91: key("=")
        case 101: if options.exercise { key("=") }
        case 108: if options.exercise { key("-") }
        case 111: key("-")
        case 118: if !config.battle { key("j") }
        case 136: click(alt)
        case 150: key("f")
        case 155: key(" ")
        case 159: boxSelect(false)
        case 165: command()
        case 170:
            if config.battle { attack() } else { synthetic(.rightMouseDown, at: onMap(0.55, 0.66)) }
        case 175: key("n")
        case 183: key(" ")
        case 185, 186: click("in")
        case 187, 188, 189: if config.battle { click("in") }
        case 190: if config.battle { key("g") }
        case 201: if config.battle { key("v") }
        case 205: if config.battle { key("h") }
        case 208:
            if config.battle {
                key("v")
                key("h")
            }
        case 216: click(options.scenario.scene)
        default: break
        }
    }
    func needsCapture(_ info: Frame) -> Bool {
        let next = frameID + 1
        if [17, 60, 83, 109, 153, 172, 199, 224].contains(next) { return true }
        return config.battle && next > 190 && info.hits > 0 && info.bullets > 0 && !captured.contains("effects")
    }
    func captureFrame(_ readback: Capture?, info: Frame, id: Int, scale: CGFloat) throws {
        guard let trace, let image = readback?.image() else { throw problem("无法读取当前 Metal 画面") }
        let tag = String(format: "%04d", id) + "-" + info.scene
        let width = Int((bounds.width * scale).rounded())
        let height = Int((bounds.height * scale).rounded())
        guard
            let ctx = CGContext(
                data: nil, width: width, height: height, bitsPerComponent: 8, bytesPerRow: 0,
                space: CGColorSpaceCreateDeviceRGB(), bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)
        else { throw problem("创建帧导出画布失败") }
        ctx.saveGState()
        ctx.translateBy(x: 0, y: CGFloat(height))
        ctx.scaleBy(x: scale, y: -scale)
        NSGraphicsContext.saveGraphicsState()
        NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: true)
        paint()
        NSGraphicsContext.restoreGraphicsState()
        ctx.restoreGState()
        let dest = CGRect(
            x: mapRect.minX * scale, y: CGFloat(height) - mapRect.maxY * scale,
            width: mapRect.width * scale, height: mapRect.height * scale)
        ctx.interpolationQuality = .none
        ctx.draw(image, in: dest)
        guard let img = ctx.makeImage(),
            let data = NSBitmapImageRep(cgImage: img).representation(using: .png, properties: [:])
        else { throw problem("输出 PNG 失败") }
        try data.write(to: trace.folder.appendingPathComponent(tag + ".png"), options: .withoutOverwriting)
        captured.insert(tag)
        if id > 190 && config.battle && info.hits > 0 && info.bullets > 0 { captured.insert("effects") }
        record(
            "capture",
            [
                "file": tag + ".png", "hits": info.hits, "projectiles": info.bullets, "hash": info.hash,
                "source": "Metal drawable readback + synchronous HUD", "width": width, "height": height,
            ])
    }
}
