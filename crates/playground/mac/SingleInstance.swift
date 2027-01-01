import Darwin
import Foundation

/// One process per user, independent of the app's path or build number.
final class SingleInstance {
    // All ranges start at byte zero. F_GETLK returns the *whole* conflicting
    // range and its PID atomically, even before AppKit starts. No PID file or
    // stale mode to trust after a crash. Length zero means through EOF.
    private static let interactive: off_t = 1
    private static let automatic: off_t = 2
    private static let closing: off_t = 0

    private let file: FileHandle
    private(set) var isClosing = false

    static func reopenName(_ pid: pid_t) -> Notification.Name {
        Notification.Name("dev.simivo.playground.reopen.\(getuid()).\(pid)")
    }

    private static func range(_ length: off_t) -> flock {
        var lock = flock()
        lock.l_type = Int16(F_WRLCK)
        lock.l_whence = Int16(SEEK_SET)
        lock.l_len = length
        return lock
    }

    private static func lockError(_ code: Int32) -> Error {
        problem("Simivo Playground 启动锁错误：\(String(cString: strerror(code)))")
    }

    // nil means an ordinary launch has been forwarded to a live interactive owner.
    init?(automatic: Bool, directory: URL = .applicationSupportDirectory) throws {
        let folder = directory.appendingPathComponent("dev.simivo.playground", isDirectory: true)
        try FileManager.default.createDirectory(
            at: folder, withIntermediateDirectories: true, attributes: [.posixPermissions: 0o700])
        let path = folder.appendingPathComponent("instance.lock").path
        // Keep this inode in place. Unlinking or opening and closing a second
        // descriptor in this process would undermine the POSIX record lock.
        let fd = open(path, O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK, 0o600)
        guard fd >= 0 else { throw Self.lockError(errno) }
        file = FileHandle(fileDescriptor: fd, closeOnDealloc: true)
        var info = stat()
        guard fstat(fd, &info) == 0 else { throw Self.lockError(errno) }
        guard info.st_mode & S_IFMT == S_IFREG, info.st_uid == getuid(), info.st_nlink == 1 else {
            throw problem("Simivo Playground 启动锁不是当前用户的独立普通文件")
        }

        // Retry only for an interrupted call, a vanished owner or a short
        // shutdown handoff. Automation never joins or wakes another run.
        for _ in 0..<10 {
            var lock = Self.range(automatic ? Self.automatic : Self.interactive)
            if fcntl(fd, F_SETLK, &lock) == 0 { return }
            let code = errno
            if code == EINTR { continue }
            guard code == EACCES || code == EAGAIN else { throw Self.lockError(code) }
            if automatic {
                throw problem("Simivo Playground 已在运行，自动测试需要独占实例，请先退出已有实例")
            }

            var owner = Self.range(0)
            guard fcntl(fd, F_GETLK, &owner) == 0 else {
                if errno == EINTR { continue }
                throw Self.lockError(errno)
            }
            if owner.l_type == F_UNLCK { continue }
            guard owner.l_type == F_WRLCK, owner.l_start == 0, owner.l_pid > 0 else {
                throw problem("Simivo Playground 启动锁已被占用，未能确认持有者")
            }
            switch owner.l_len {
            case Self.interactive:
                DistributedNotificationCenter.default().postNotificationName(
                    Self.reopenName(owner.l_pid), object: nil, userInfo: nil, deliverImmediately: true)
                return nil
            case Self.automatic:
                throw problem("Simivo Playground 正在运行自动测试，请等测试结束后再打开")
            case Self.closing:
                usleep(20_000)
            default:
                throw problem("Simivo Playground 启动锁状态未知")
            }
        }
        throw problem("Simivo Playground 正在退出或启动锁繁忙，请稍后重试")
    }

    func beginShutdown() {
        guard !isClosing else { return }
        isClosing = true
        // Extend, never unlock: keep ownership until the helper has been stopped.
        var lock = Self.range(Self.closing)
        _ = fcntl(file.fileDescriptor, F_SETLK, &lock)
    }
}
