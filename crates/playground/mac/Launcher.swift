import AppKit
import MetalKit

@main
final class Launcher: NSObject, NSApplicationDelegate, NSWindowDelegate {
    var window: PlayWindow?
    var appView: Playground?
    let options: Options
    private let instance: SingleInstance

    private init(options: Options, instance: SingleInstance) {
        self.options = options
        self.instance = instance
        super.init()
    }

    static func main() {
        var interactive = false
        do {
            signal(SIGPIPE, SIG_IGN)
            let options = try Options(CommandLine.arguments)
            interactive = !options.automatic
            guard let instance = try SingleInstance(automatic: options.automatic) else { return }
            // Older builds share a bundle ID but predate the lock. Do not
            // close or replace a legacy process already in the user's session.
            if let id = Bundle.main.bundleIdentifier,
                let legacy = NSRunningApplication.runningApplications(withBundleIdentifier: id).first(where: {
                    $0.processIdentifier != getpid() && !$0.isTerminated
                        && ($0.bundleURL.flatMap { Bundle(url: $0) }?.object(
                            forInfoDictionaryKey: "CFBundleVersion") as? String).flatMap(Int.init).map { $0 < 6 }
                            == true
                })
            {
                throw problem("已有较早版本正在运行（PID \(legacy.processIdentifier)），请先退出该版本")
            }
            let runner = Launcher(options: options, instance: instance)
            let app = NSApplication.shared
            let policy: NSApplication.ActivationPolicy = options.automatic ? .accessory : .regular
            guard app.activationPolicy() == policy || app.setActivationPolicy(policy) else {
                throw problem("设置 Simivo Playground 激活策略失败")
            }
            app.delegate = runner
            if !options.automatic {
                DistributedNotificationCenter.default().addObserver(
                    runner, selector: #selector(reopen(_:)), name: SingleInstance.reopenName(getpid()),
                    object: nil, suspensionBehavior: .deliverImmediately)
            }
            withExtendedLifetime(runner) { app.run() }
            if !options.automatic { DistributedNotificationCenter.default().removeObserver(runner) }
        } catch {
            FileHandle.standardError.write(Data((error.localizedDescription + "\n").utf8))
            if interactive {
                _ = NSApplication.shared
                NSAlert(error: error).runModal()
            }
            exit(2)
        }
    }
    func applicationDidFinishLaunching(_ notification: Notification) {
        guard appView == nil, !instance.isClosing else { return }
        do {
            let view = try Playground(options: options)
            appView = view
            let screen = NSScreen.main?.visibleFrame ?? NSRect(x: 0, y: 0, width: 1300, height: 850)
            let rect = NSRect(
                x: 0, y: 0, width: min(1220, max(936, screen.width - 64)),
                height: min(780, max(665, screen.height - 88)))
            let w = PlayWindow(
                contentRect: rect, styleMask: [.titled, .closable, .resizable, .miniaturizable],
                backing: .buffered, defer: false)
            window = w
            w.title = "Simivo Playground"
            w.contentMinSize = NSSize(width: 936, height: 665)
            w.backgroundColor = Paint.bg
            w.appearance = NSAppearance(named: .darkAqua)
            w.isReleasedWhenClosed = false
            w.delegate = self
            w.controller = view
            view.frame = rect
            w.contentView = view
            w.center()
            if options.automatic {
                w.ignoresMouseEvents = true
                w.orderFrontRegardless()
            } else {
                let bar = NSMenu()
                let app = NSMenuItem()
                bar.addItem(app)
                let actions = NSMenu()
                actions.addItem(withTitle: "操作指南", action: #selector(help), keyEquivalent: "?").target = self
                actions.addItem(.separator())
                actions.addItem(withTitle: "关闭窗口", action: #selector(NSWindow.performClose(_:)), keyEquivalent: "w")
                actions.addItem(
                    withTitle: "退出 Simivo Playground", action: #selector(NSApplication.terminate(_:)),
                    keyEquivalent: "q")
                app.submenu = actions
                NSApp.mainMenu = bar
                showWindow()
            }
            view.layoutSubtreeIfNeeded()
            view.start()
        } catch {
            FileHandle.standardError.write(Data((error.localizedDescription + "\n").utf8))
            if !options.automatic { NSAlert(error: error).runModal() }
            exit(2)
        }
    }
    private func showWindow() {
        // An early reopen needs no extra window: the initial launch calls us too.
        guard !options.automatic, !instance.isClosing, let window else { return }
        if NSApp.isHidden { NSApp.unhide(nil) }
        if window.isMiniaturized { window.deminiaturize(nil) }
        window.makeKeyAndOrderFront(nil)
        NSApp.activate()
    }
    @objc private func reopen(_ notification: Notification) { showWindow() }
    func applicationShouldHandleReopen(_ sender: NSApplication, hasVisibleWindows: Bool) -> Bool {
        showWindow()
        return false
    }
    @objc func help() { appView?.action("help") }
    func windowDidChangeScreen(_ notification: Notification) {
        appView?.renderer.followDisplay(window?.screen)
    }
    func applicationDidChangeScreenParameters(_ notification: Notification) {
        appView?.renderer.followDisplay(window?.screen)
    }
    func windowDidResignKey(_ notification: Notification) { appView?.clearDrags() }
    func windowWillClose(_ notification: Notification) {
        guard !instance.isClosing else { return }
        instance.beginShutdown()
        NSApp.terminate(nil)
    }
    func applicationWillTerminate(_ notification: Notification) {
        instance.beginShutdown()
        appView?.host.stop()
    }
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
