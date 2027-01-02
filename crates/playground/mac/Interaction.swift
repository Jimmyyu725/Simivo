import Cocoa

extension Playground {
    func enqueue(_ action: String, _ a: [CGFloat] = [], _ b: [CGFloat] = [], radius: CGFloat = 0) {
        guard packet != nil && !needsReset && pending.count < 128 else { return }
        sequence += 1
        arrivals[sequence] = clockNS()
        var cmd: Info = ["action": action, "id": sequence, "radius": radius]
        if !a.isEmpty { cmd["a"] = a }
        if !b.isEmpty { cmd["b"] = b }
        pending.append(cmd)
        var log = cmd
        log["ns"] = arrivals[sequence]
        record("intent", log)
    }
    @objc func population(_ item: NSMenuItem) {
        var next = config
        next.count = item.tag
        load(next)
    }
    func action(_ key: String) {
        record("action-before", ["action": key])
        switch key {
        case "city", "sandbox", "battle", "evacuation":
            if config.scene != key {
                var next = Scenario(scene: key)
                next.count = next.sizes[0]
                load(next)
            }
        case "dense":
            var next = config
            next.dense.toggle()
            load(next)
        case "population":
            let menu = NSMenu()
            for n in config.sizes {
                let title =
                    num(n)
                    + (config.battle ? "  ·  每方 " + num(n / 2) : (config.evacuation ? " 名人员" : " 个单位"))
                let item = menu.addItem(withTitle: title, action: #selector(population(_:)), keyEquivalent: "")
                item.target = self
                item.tag = n
                item.state = n == config.count ? .on : .off
            }
            menu.popUp(positioning: nil, at: CGPoint(x: bounds.width - 196, y: 50), in: self)
        case "reset": load(config)
        case "pause": changePause(!paused)
        case "motion": smoothing.toggle()
        case "mute":
            audioMuted.toggle()
            mediaAudio.setMuted(audioMuted)
            feedbackError = false
            feedback = audioMuted ? "已静音（模拟与排程继续）" : "已开启音效输出"
        case "step":
            changePause(true)
            singles += 1
        case "faster": speed = min(speed * 2, 4)
        case "slower": speed = max(speed / 2, 0.25)
        case "jam": if !config.battle { enqueue("jam") }
        case "box", "line", "wedge":
            formation = key
            enqueue(key)
        case "clear": enqueue(key)
        case "fog": fog.toggle()
        case "health": health.toggle()
        case "in": camera.scale(1.35, at: camera.mid)
        case "out": camera.scale(1 / 1.35, at: camera.mid)
        case "fit": camera.reset(config.extent, whole: true)
        case "front":
            if config.battle, let p = packet?.info.enemy {
                camera.center = CGPoint(x: p[0], y: p[1])
                camera.zoom = max(camera.fit, 1.9)
                camera.pan(0, 0)
                feedback = "已定位最近交战区"
            }
        case "help":
            let alert = NSAlert()
            alert.messageText = "操作指南"
            alert.informativeText = """
                滚轮或触控板缩放，WASD 或中键拖动画面，F 查看全图。
                左键框选，右键移动；会战中按住 Shift 右键指定可见敌军。城市中车辆按路网行驶，只能指挥行人。疏散中左键框选救援队，右键派遣清障或护送受困平民。

                空格 暂停或继续    N 单步    − / + 调速    M 静音切换
                J 制造或解除拥堵（疏散：触发余震或解除险情）    R 重置    Esc 关闭
                1 城市    2 会战    3 沙盒    4 疏散
                会战：Z 方阵    X 横队    C 楔形    G 交战区    V 迷雾    H 血条
                缩放至近景查看血条。V 仅切换地表暗幕，不显示隐蔽目标。I 切换平滑。
                """
            if let window { alert.beginSheetModal(for: window) }
        default: break
        }
        record("action-after", ["action": key])
        needsDisplay = true
    }
    func local(_ event: NSEvent) -> CGPoint {
        var p = event.locationInWindow
        if event.window == nil, let w = window { p = w.convertPoint(fromScreen: p) }
        return convert(p, from: nil)
    }
    func mapPoint(_ p: CGPoint) -> CGPoint {
        CGPoint(
            x: max(0, min(mapRect.width, p.x - mapRect.minX)), y: max(0, min(mapRect.height, p.y - mapRect.minY)))
    }
    func handle(_ event: NSEvent) -> Bool {
        if ending { return false }
        switch event.type {
        case .keyDown, .keyUp:
            guard !event.modifierFlags.contains(.command), let k = event.charactersIgnoringModifiers?.lowercased()
            else { return false }
            if ["w", "a", "s", "d"].contains(k) {
                if event.type == .keyDown { keys.insert(k) } else { keys.remove(k) }
                if !event.isARepeat { record(event.type == .keyDown ? "key-down" : "key-up", ["key": k]) }
                return true
            }
            guard event.type == .keyDown && !event.isARepeat else { return false }
            if event.keyCode == 53 {
                window?.performClose(nil)
                return true
            }
            let names = [
                " ": "pause", "n": "step", "-": "slower", "=": "faster", "+": "faster",
                "i": "motion", "m": "mute", "1": "city", "2": "battle", "3": "sandbox", "4": "evacuation", "j": "jam",
                "f": "fit", "g": "front", "r": "reset",
                "v": "fog", "h": "health", "z": "box", "x": "line", "c": "wedge", "\u{7f}": "clear",
            ]
            if let key = names[k] {
                action(key)
                return true
            }
            return false
        case .leftMouseDown, .leftMouseDragged, .leftMouseUp, .rightMouseDown, .otherMouseDown, .otherMouseDragged,
            .otherMouseUp, .scrollWheel, .magnify:
            let p = local(event)
            let q = mapPoint(p)
            let inside = mapRect.contains(p)
            guard bounds.contains(p) || drag != nil || panOrigin != nil || pressed != nil else { return false }
            switch event.type {
            case .scrollWheel, .magnify:
                guard inside && drag == nil else { return false }
                let factor: CGFloat
                if event.type == .magnify {
                    factor = max(0.5, 1 + event.magnification)
                } else {
                    factor = pow(
                        1.20, max(-3, min(3, event.scrollingDeltaY * (event.hasPreciseScrollingDeltas ? 0.04 : 1))))
                }
                zoom(factor, at: q, origin: "window")
            case .leftMouseDown:
                pressed = controls().first { $0.rect.contains(p) }?.name
                if pressed == nil && inside && packet != nil { drag = (q, q) }
            case .leftMouseDragged:
                if let d = drag { drag = (d.0, q) }
            case .leftMouseUp:
                defer {
                    pressed = nil
                    drag = nil
                }
                if let k = pressed {
                    if controls().contains(where: { $0.name == k && $0.rect.contains(p) }) { action(k) }
                } else if let d = drag {
                    var a = camera.world(d.0)
                    var b = camera.world(q)
                    record(
                        "marquee",
                        [
                            "start": [d.0.x, d.0.y], "end": [q.x, q.y],
                            "worldStart": [a.x, a.y], "worldEnd": [b.x, b.y],
                        ])
                    let click = hypot(d.0.x - q.x, d.0.y - q.y) < 4
                    if click {
                        let range = 5 / camera.zoom
                        a = CGPoint(x: b.x - range, y: b.y - range)
                        b = CGPoint(x: b.x + range, y: b.y + range)
                    }
                    let left = max(0, min(a.x, b.x))
                    let top = max(0, min(a.y, b.y))
                    let right = min(camera.extent, max(a.x, b.x))
                    let bottom = min(camera.extent, max(a.y, b.y))
                    if left >= right || top >= bottom {
                        enqueue("clear")
                    } else {
                        enqueue("select", [left, top], [right, bottom])
                    }
                }
            case .rightMouseDown:
                guard inside && drag == nil && packet != nil else { return false }
                let to = camera.clipped(q)
                let attack = config.battle && event.modifierFlags.contains(.shift)
                enqueue(attack ? "attack" : (config.battle ? "order" : "move"), to, radius: 12 / camera.zoom)
                ping = (CGPoint(x: to[0], y: to[1]), clockNS(), attack)
            case .otherMouseDown: if inside { panOrigin = q }
            case .otherMouseDragged:
                if let last = panOrigin {
                    camera.pan(last.x - q.x, last.y - q.y)
                    panOrigin = q
                }
            case .otherMouseUp:
                panOrigin = nil
                record("pan-end")
            default: return false
            }
            return true
        default: return false
        }
    }
    func zoom(_ factor: CGFloat, at q: CGPoint, origin: String) {
        let before = camera.world(q)
        camera.scale(factor, at: q)
        let after = camera.world(q)
        record(
            "zoom",
            [
                "origin": origin, "screen": [q.x, q.y], "before": [before.x, before.y],
                "after": [after.x, after.y],
                "errorPoints": hypot(before.x - after.x, before.y - after.y) * camera.zoom,
            ])
    }
    func clearDrags() {
        keys.removeAll()
        drag = nil
        panOrigin = nil
        pressed = nil
    }
}
