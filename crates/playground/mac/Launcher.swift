import AppKit
import MetalKit

@main
final class Launcher: NSObject, NSApplicationDelegate, NSWindowDelegate {
    var window: PlayWindow?
    var appView: Playground?
    var options: Options!
    static func main() {
        do {
            signal(SIGPIPE, SIG_IGN)
            let runner = Launcher()
            runner.options = try Options(CommandLine.arguments)
            let app = NSApplication.shared
            app.setActivationPolicy(runner.options.automatic ? .accessory : .regular)
            app.delegate = runner
            withExtendedLifetime(runner) { app.run() }
        } catch {
            FileHandle.standardError.write(Data((error.localizedDescription + "\n").utf8))
            exit(2)
        }
    }
    func applicationDidFinishLaunching(_ notification: Notification) {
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
                w.makeKeyAndOrderFront(nil)
                NSApp.activate(ignoringOtherApps: true)
            }
            view.layoutSubtreeIfNeeded()
            view.start()
        } catch {
            FileHandle.standardError.write(Data((error.localizedDescription + "\n").utf8))
            if !options.automatic { NSAlert(error: error).runModal() }
            exit(2)
        }
    }
    @objc func help() { appView?.action("help") }
    func windowDidChangeScreen(_ notification: Notification) {
        appView?.renderer.followDisplay(window?.screen)
    }
    func applicationDidChangeScreenParameters(_ notification: Notification) {
        appView?.renderer.followDisplay(window?.screen)
    }
    func windowDidResignKey(_ notification: Notification) { appView?.clearDrags() }
    func windowWillClose(_ notification: Notification) { NSApp.terminate(nil) }
    func applicationWillTerminate(_ notification: Notification) { appView?.host.stop() }
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
