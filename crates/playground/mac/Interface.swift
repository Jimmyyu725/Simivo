import Cocoa

extension NSColor {
    convenience init(hex: Int, a: CGFloat = 1) {
        self.init(
            srgbRed: CGFloat((hex >> 16) & 255) / 255, green: CGFloat((hex >> 8) & 255) / 255,
            blue: CGFloat(hex & 255) / 255, alpha: a)
    }
}
enum Paint {
    static let bg = NSColor(hex: 0x0b121b), panel = NSColor(hex: 0x111b27), button = NSColor(hex: 0x1b2a39)
    static let text = NSColor(hex: 0xf0f6fc), faint = NSColor(hex: 0x98adbf), dim = NSColor(hex: 0x304153)
    static let mint = NSColor(hex: 0x56e2cd), ink = NSColor(hex: 0x0b292b), gold = NSColor(hex: 0xffbd66)
    static let coral = NSColor(hex: 0xff7970), lime = NSColor(hex: 0xd8fa84)
}
func box(_ r: NSRect, _ color: NSColor, _ radius: CGFloat = 0) {
    color.setFill()
    NSBezierPath(roundedRect: r, xRadius: radius, yRadius: radius).fill()
}
func stroke(_ r: NSRect, _ color: NSColor, _ radius: CGFloat = 0, _ width: CGFloat = 1) {
    color.setStroke()
    let inset = width / 2
    let path = NSBezierPath(
        roundedRect: r.insetBy(dx: inset, dy: inset), xRadius: max(0, radius - inset),
        yRadius: max(0, radius - inset))
    path.lineWidth = width
    path.stroke()
}
func rule(_ x: CGFloat, _ y: CGFloat, _ w: CGFloat) {
    box(NSRect(x: x, y: y, width: w, height: 1), Paint.dim.withAlphaComponent(0.58))
}
func label(
    _ s: String, _ x: CGFloat, _ y: CGFloat, _ w: CGFloat, _ size: CGFloat = 13, _ color: NSColor = Paint.text,
    _ weight: NSFont.Weight = .regular, _ align: NSTextAlignment = .left, _ mono: Bool = false
) {
    let p = NSMutableParagraphStyle()
    p.alignment = align
    p.lineBreakMode = .byTruncatingTail
    let font =
        mono
        ? NSFont.monospacedDigitSystemFont(ofSize: size, weight: weight)
        : NSFont.systemFont(ofSize: size, weight: weight)
    (s as NSString).draw(
        in: NSRect(x: x, y: y, width: w, height: size * 1.6 + 2),
        withAttributes: [.paragraphStyle: p, .font: font, .foregroundColor: color])
}
func icon(_ name: String, _ x: CGFloat, _ y: CGFloat, _ size: CGFloat, _ color: NSColor) {
    let config = NSImage.SymbolConfiguration(pointSize: size, weight: .medium)
        .applying(.init(paletteColors: [color]))
    guard
        let image = NSImage(systemSymbolName: name, accessibilityDescription: nil)?.withSymbolConfiguration(config)
    else { return }
    let fit = size / max(image.size.width, image.size.height)
    let w = image.size.width * fit
    let h = image.size.height * fit
    image.draw(
        in: NSRect(x: x + (size - w) / 2, y: y + (size - h) / 2, width: w, height: h),
        from: .zero, operation: .sourceOver, fraction: 1, respectFlipped: true, hints: nil)
}
struct Hit {
    let name: String
    let rect: NSRect
}
extension Playground {
    var side: CGFloat { 268 }
    var mapRect: NSRect { NSRect(x: 0, y: 63, width: bounds.width - side, height: bounds.height - 128) }
    func controls() -> [Hit] {
        let x = bounds.width - side + 18
        let w = side - 36
        let bar = bounds.height - 49
        let b = bounds.width * 0.5 - 166
        var h = [
            Hit(name: "city", rect: NSRect(x: b, y: 14, width: 80, height: 34)),
            Hit(name: "battle", rect: NSRect(x: b + 84, y: 14, width: 80, height: 34)),
            Hit(name: "sandbox", rect: NSRect(x: b + 168, y: 14, width: 80, height: 34)),
            Hit(name: "evacuation", rect: NSRect(x: b + 252, y: 14, width: 80, height: 34)),
            Hit(name: "population", rect: NSRect(x: bounds.width - 200, y: 14, width: 142, height: 34)),
            Hit(name: "reset", rect: NSRect(x: bounds.width - 49, y: 14, width: 34, height: 34)),
            Hit(name: "pause", rect: NSRect(x: 16, y: bar, width: 83, height: 34)),
            Hit(name: "step", rect: NSRect(x: 106, y: bar, width: 72, height: 34)),
            Hit(name: "slower", rect: NSRect(x: 197, y: bar, width: 32, height: 34)),
            Hit(name: "faster", rect: NSRect(x: 291, y: bar, width: 32, height: 34)),
            Hit(name: "motion", rect: NSRect(x: 342, y: bar, width: 78, height: 34)),
            Hit(name: "mute", rect: NSRect(x: 428, y: bar, width: 72, height: 34)),
            Hit(name: "out", rect: NSRect(x: mapRect.width - 165, y: bar, width: 32, height: 34)),
            Hit(name: "in", rect: NSRect(x: mapRect.width - 82, y: bar, width: 32, height: 34)),
            Hit(name: "fit", rect: NSRect(x: mapRect.width - 44, y: bar, width: 32, height: 34)),
            Hit(name: "help", rect: NSRect(x: x, y: bar, width: w, height: 34)),
        ]
        if config.battle {
            for (i, title) in ["box", "line", "wedge"].enumerated() {
                h.append(Hit(name: title, rect: NSRect(x: x + CGFloat(i) * 79, y: 441, width: 74, height: 32)))
            }
            h += [
                Hit(name: "fog", rect: NSRect(x: x, y: 481, width: 112, height: 32)),
                Hit(name: "health", rect: NSRect(x: x + 120, y: 481, width: 112, height: 32)),
                Hit(name: "dense", rect: NSRect(x: x, y: 521, width: w, height: 32)),
            ]
        } else {
            let top: CGFloat = config.evacuation ? 462 : 441
            h.append(Hit(name: "jam", rect: NSRect(x: x, y: top, width: w, height: 35)))
            h.append(Hit(name: "clear", rect: NSRect(x: x, y: top + 43, width: w, height: 33)))
        }
        return h
    }
    func paint() {
        let b = bounds.width
        let x = b - side + 18
        let w = side - 36
        let info = packet?.info
        let bar = bounds.height - 49
        box(bounds, Paint.bg)
        box(NSRect(x: b - side, y: 63, width: side, height: bounds.height - 128), Paint.panel)
        rule(0, 62, b)
        rule(0, bounds.height - 65, b)
        box(NSRect(x: b - side, y: 63, width: 1, height: bounds.height - 128), Paint.dim)
        box(NSRect(x: 18, y: 14, width: 34, height: 34), Paint.mint, 10)
        icon("square.3.layers.3d", 23, 19, 24, Paint.ink)
        label("Simivo", 62, 11, 175, 19, Paint.text, .bold)
        label("P L A Y G R O U N D", 63, 35, 175, 9, Paint.faint, .semibold)
        let tabs = NSRect(x: b * 0.5 - 170, y: 10, width: 340, height: 42)
        box(tabs, Paint.panel, 12)
        stroke(tabs, Paint.dim.withAlphaComponent(0.45), 12)
        label("实时监测", x, 76, w, 14, Paint.text, .semibold)
        let live = paused ? "已暂停" : (info == nil ? "初始化" : "运行中")
        let dot = paused ? Paint.gold : Paint.mint
        let badge = NSRect(x: x + w - 69, y: 74, width: 69, height: 23)
        box(badge, dot.withAlphaComponent(0.10), 10)
        stroke(badge, dot.withAlphaComponent(0.28), 10)
        box(NSRect(x: x + w - 60, y: 82, width: 7, height: 7), dot, 4)
        label(live, x + w - 47, 77, 43, 11, dot, .medium)
        label(presentHz > 0 ? fmt(presentHz, 1) : "—", x, 102, 117, 35, Paint.text, .medium, .left, true)
        label("呈现 FPS · 目标 \(renderer.view.preferredFramesPerSecond)", x, 146, 116, 11, Paint.faint)
        label(
            !paused && rate == 0 && startTick == 0 ? "—" : fmt(rate, 1), x + 122, 102, w - 122, 35, Paint.mint,
            .medium, .left, true)
        label("模拟步 / 秒", x + 122, 146, 110, 11, Paint.faint)
        let chart = NSRect(x: x, y: 168, width: w, height: 38)
        box(chart, Paint.bg, 6)
        stroke(chart, Paint.dim.withAlphaComponent(0.45), 6)
        if history.count > 1 {
            let path = NSBezierPath()
            for (i, n) in history.enumerated() {
                let p = CGPoint(
                    x: x + 4 + (w - 8) * CGFloat(i) / CGFloat(history.count - 1),
                    y: chart.maxY - 4 - CGFloat(min(1, n / 36)) * 30)
                if i == 0 { path.move(to: p) } else { path.line(to: p) }
            }
            path.lineWidth = 1.45
            Paint.mint.setStroke()
            path.stroke()
        }
        func pair(_ key: String, _ value: String, _ y: CGFloat, _ tint: NSColor = Paint.text) {
            label(key, x, y, 108, 12, Paint.faint)
            label(value, x + 100, y, w - 100, 12, tint, .medium, .right, true)
        }
        pair("呈现间隔", interval > 0 ? fmt(interval, 2) + " ms" : "—", 214)
        pair("CPU · 模拟每步", simMs > 0 ? fmt(simMs, 2) + " ms" : "—", 235)
        pair("GPU · 绘制", gpuMs > 0 ? fmt(gpuMs, 2) + " ms" : "—", 256)
        pair("输入 · 首呈现", inputMs.isFinite && inputMs > 0 ? fmt(inputMs, 2) + " ms" : "—", 277)
        pair("内存 · 双进程", rss > 0 ? fmt(rss, 0) + " MiB" : "—", 298)
        rule(x, 326, w)
        label(config.heading, x, 339, 140, 14, Paint.text, .semibold)
        label("T  " + num(info?.tick ?? 0), x + 105, 340, w - 105, 12, Paint.faint, .medium, .right, true)
        let names =
            config.battle
            ? ["我方存活", "可见对手"]
            : (config.city ? ["行人", "车辆"] : (config.evacuation ? ["救援队", "已撤离"] : ["移动中", "已排队"]))
        let a =
            config.battle
            ? info?.alive.first ?? 0
            : (config.city
                ? config.count - config.count / 10
                : (config.evacuation ? info?.alive.first ?? 0 : (info?.moving ?? 0)))
        let c =
            config.battle
            ? info?.visibleEnemies ?? 0
            : (config.city
                ? config.count / 10
                : (config.evacuation ? info?.arrived ?? 0 : (info?.queued ?? 0)))
        for i in 0...1 {
            let left = x + CGFloat(i) * 122
            let col = i == 0 ? Paint.mint : (config.battle ? Paint.coral : (config.evacuation ? Paint.lime : Paint.gold))
            box(NSRect(x: left, y: 377, width: 7, height: 7), col, 3)
            label(names[i], left + 13, 371, 90, 11, Paint.faint)
            label(num(i == 0 ? a : c), left, 390, 112, 18, col, .semibold, .left, true)
        }
        if config.evacuation {
            pair("受困待援", num(info?.queued ?? 0), 416, (info?.queued ?? 0) > 0 ? Paint.gold : Paint.text)
            pair("残余路障", num(info?.engaged.first ?? 0), 437)
        } else {
            pair(
                config.battle ? "我方交战" : "本步等待",
                num(config.battle ? info?.engaged.first ?? 0 : (info?.queued ?? 0)), 416)
        }
        let end = bounds.height - 65
        let sy: CGFloat = config.battle ? 562 : (config.evacuation ? 551 : 530)
        if sy + 34 < end {
            rule(x, sy, w)
            pair("已选择", num(info?.selected ?? 0), sy + 11, Paint.lime)
        }
        if sy + 60 < end {
            label(feedback, x, sy + 35, w, 12, feedbackError ? Paint.coral : Paint.faint, .medium)
        }
        let my = sy + 58
        var mediaShown = false
        if let m = info?.media, my + 40 < end {
            mediaShown = true
            rule(x, my, w)
            let statsText = "资产 \(m.assetsLoaded) · 动画 \(m.activeAnimations) · 音轨 \(m.activeVoices)"
            label(statsText, x, my + 5, 142, 10.5, Paint.faint, .regular, .left, true)
            let audioSnap = mediaAudio.snapshot()
            let audioText: String
            let audioColor: NSColor
            if audioSnap.reason == "benchmark-bypass" {
                audioText = "音效：基准跳过"
                audioColor = Paint.faint
            } else if audioSnap.degradedNoDevice || !audioSnap.deviceAvailable || !audioSnap.engineRunning {
                audioText = "音效：无设备降级"
                audioColor = Paint.gold
            } else if audioSnap.muted {
                audioText = "音效：已静音"
                audioColor = Paint.faint
            } else {
                audioText = "音效：硬件就绪"
                audioColor = Paint.mint
            }
            label(audioText, x + 142, my + 5, w - 142, 10.5, audioColor, .medium, .right)

            let pulse = CGFloat(m.pulseLevel.isFinite ? min(1.0, max(0.0, m.pulseLevel)) : 0.0)
            let alert = CGFloat(m.alertLevel.isFinite ? min(1.0, max(0.0, m.alertLevel)) : 0.0)
            let barY = my + 25
            let trackW: CGFloat = 85

            label("脉冲", x, my + 22, 26, 10, Paint.faint)
            let pulseTrack = NSRect(x: x + 26, y: barY, width: trackW, height: 6)
            box(pulseTrack, Paint.bg, 3)
            stroke(pulseTrack, Paint.dim.withAlphaComponent(0.45), 3)
            if pulse > 0.01 {
                let fillW = min(trackW, max(4, trackW * pulse))
                box(NSRect(x: pulseTrack.minX, y: barY, width: fillW, height: 6), Paint.mint, 3)
            }

            let rightX = x + 121
            label("警报", rightX, my + 22, 26, 10, Paint.faint)
            let alertTrack = NSRect(x: rightX + 26, y: barY, width: trackW, height: 6)
            box(alertTrack, Paint.bg, 3)
            stroke(alertTrack, Paint.dim.withAlphaComponent(0.45), 3)
            if alert > 0.01 {
                let fillW = min(trackW, max(4, trackW * alert))
                let alertColor = alert > 0.6 ? Paint.coral : Paint.gold
                box(NSRect(x: alertTrack.minX, y: barY, width: fillW, height: 6), alertColor, 3)
            }
        }
        let tipsReady = mediaShown ? (my + 42 < end - 31) : (sy + 95 < end)
        if tipsReady {
            let tips =
                config.battle
                ? "右键移动   ·   按住 ⇧ 右键攻击"
                : (config.evacuation ? "左键框选救援队   ·   右键派遣清障/护送" : "左键框选   ·   右键下达移动指令")
            label(tips, x, end - 31, w, 11, Paint.faint)
        }
        label(speedLabel, 230, bar + 7, 60, 14, Paint.text, .semibold, .center, true)
        label(
            fmt(Double(camera.zoom / camera.fit), 1) + "×", mapRect.width - 133, bar + 8, 51, 12, Paint.faint,
            .medium, .center, true)
        for item in controls() {
            let r = item.rect
            var active = false
            var primary = false
            var title = ""
            var symbol = ""
            switch item.name {
            case "city":
                title = "城市"
                symbol = "building.2"
                active = config.city
            case "battle":
                title = "会战"
                symbol = "scope"
                active = config.battle
            case "sandbox":
                title = "沙盒"
                symbol = "square.dashed"
                active = config.scene == "sandbox"
            case "evacuation":
                title = "疏散"
                symbol = "cross.case"
                active = config.evacuation
            case "population":
                title = num(config.count) + (config.evacuation ? "  人员" : "  单位")
                symbol = "chevron.up.chevron.down"
            case "reset": symbol = "arrow.counterclockwise"
            case "pause":
                title = paused ? "继续" : "暂停"
                symbol = paused ? "play.fill" : "pause.fill"
                primary = true
            case "step":
                title = "单步"
                symbol = "forward.end"
            case "slower", "out": symbol = "minus"
            case "faster", "in": symbol = "plus"
            case "motion":
                title = smoothing ? "平滑" : "原步"
                symbol = smoothing ? "waveform.path" : "stairs"
                active = smoothing
            case "mute":
                title = audioMuted ? "静音" : "音效"
                symbol = audioMuted ? "speaker.slash" : "speaker.wave.2"
                active = !audioMuted
            case "fit": symbol = "viewfinder"
            case "help":
                title = "键鼠操作说明"
                symbol = "keyboard"
            case "box":
                title = "方阵"
                active = formation == "box"
            case "line":
                title = "横队"
                active = formation == "line"
            case "wedge":
                title = "楔形"
                active = formation == "wedge"
            case "health":
                title = "血条"
                symbol = "heart"
                active = health
            case "fog":
                title = "迷雾"
                symbol = "cloud.fog"
                active = fog
            case "dense":
                title = config.dense ? "切换至分散战场" : "切换至密集战场"
                symbol = "arrow.left.arrow.right"
            case "jam":
                title =
                    config.evacuation
                    ? ((info?.jam == true) ? "解除险情" : "触发余震")
                    : ((info?.jam == true) ? "解除拥堵" : "制造拥堵")
                symbol = config.evacuation ? "exclamationmark.triangle" : "car.2"
                active = info?.jam == true
            case "clear":
                title = "取消选择"
                symbol = "selection.pin.in.out"
            default: break
            }
            let ink = primary ? Paint.ink : (active ? Paint.mint : Paint.text)
            let color = primary ? Paint.mint : (active ? Paint.mint.withAlphaComponent(0.16) : Paint.button)
            box(r, color, 8)
            if active && !primary { stroke(r, Paint.mint.withAlphaComponent(0.32), 8) }
            if title.isEmpty {
                icon(symbol, r.midX - 8, r.midY - 8, 16, ink)
            } else {
                let a = title as NSString
                let width = a.size(withAttributes: [.font: NSFont.systemFont(ofSize: 13, weight: .medium)]).width
                let left = r.midX - (width + (symbol.isEmpty ? 0 : 23)) / 2
                if !symbol.isEmpty { icon(symbol, left, r.midY - 8, 16, ink) }
                label(title, left + (symbol.isEmpty ? 0 : 23), r.midY - 9, width + 4, 13, ink, .medium)
            }
        }
    }
    override func draw(_ dirtyRect: NSRect) { paint() }
}
