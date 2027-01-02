import AVFoundation
import Foundation

struct AudioTelemetry {
    let deviceAvailable: Bool
    let engineRunning: Bool
    let degradedNoDevice: Bool
    let muted: Bool
    let cuesReceived: Int
    let deviceOutputVoices: Int
    let mutedSkips: Int
    let reason: String
}

/// Real macOS AVAudioEngine playback with graceful no-device degradation.
/// Never alters macOS system volume and never blocks the MTKView render thread.
final class MediaAudio {
    private struct ToneKey: Hashable {
        let freqHz: Int
        let durationMs: Int
    }

    private static let sampleRate: Double = 44_100
    private static let poolSize = 6
    private static let maxCachedBuffers = 32
    private static let activeMixVolume: Float = 0.35

    private let allowHardwareOutput: Bool
    private let queue = DispatchQueue(label: "live.simivo.playground.audio", qos: .utility)
    private let format = AVAudioFormat(standardFormatWithSampleRate: MediaAudio.sampleRate, channels: 1)
    private let lock = NSLock()

    // Owned exclusively by `queue` (except teardown in deinit).
    private var engine: AVAudioEngine?
    private var players: [AVAudioPlayerNode] = []
    private var nextPlayer = 0
    private var cache: [ToneKey: AVAudioPCMBuffer] = [:]
    private var cacheOrder: [ToneKey] = []
    private var currentGeneration = -1

    // Protected by `lock`.
    private var configObserver: NSObjectProtocol?
    private var stopped = false
    private var deviceAvailable = false
    private var engineRunning = false
    private var degradedNoDevice = true
    private var muted = false
    private var cuesReceived = 0
    private var deviceOutputVoices = 0
    private var mutedSkips = 0
    private var reason: String

    init(allowHardwareOutput: Bool) {
        self.allowHardwareOutput = allowHardwareOutput
        self.degradedNoDevice = allowHardwareOutput
        self.reason = allowHardwareOutput ? "no-audio-device" : "benchmark-bypass"
        if allowHardwareOutput {
            queue.async { [weak self] in
                self?.setupEngineOnQueue()
            }
        }
    }

    deinit {
        lock.lock()
        let observer = configObserver
        configObserver = nil
        stopped = true
        lock.unlock()
        if let observer {
            NotificationCenter.default.removeObserver(observer)
        }
        for player in players {
            player.stop()
        }
        engine?.stop()
    }

    func play(cues: [MediaCue], generation: Int) {
        guard !cues.isEmpty else { return }
        if !allowHardwareOutput {
            lock.lock()
            cuesReceived += cues.count
            lock.unlock()
            return
        }
        queue.async { [weak self] in
            self?.playOnQueue(cues: cues, generation: generation)
        }
    }

    func setMuted(_ newMuted: Bool) {
        lock.lock()
        muted = newMuted
        reason = computeReasonLocked()
        lock.unlock()

        guard allowHardwareOutput else { return }
        queue.async { [weak self] in
            guard let self, !self.isStoppedLocked() else { return }
            if let engine = self.engine {
                engine.mainMixerNode.outputVolume = newMuted ? 0.0 : Self.activeMixVolume
            }
            if newMuted {
                self.stopAllPlayersOnQueue()
            }
        }
    }

    func resetGeneration() {
        guard allowHardwareOutput else { return }
        queue.async { [weak self] in
            guard let self, !self.isStoppedLocked() else { return }
            self.stopAllPlayersOnQueue()
            self.currentGeneration = -1
        }
    }

    func drain(timeoutMs: Int = 100) {
        guard allowHardwareOutput else { return }
        let semaphore = DispatchSemaphore(value: 0)
        queue.async { semaphore.signal() }
        _ = semaphore.wait(timeout: .now() + .milliseconds(max(1, timeoutMs)))
    }

    func stop() {
        lock.lock()
        if stopped {
            lock.unlock()
            return
        }
        stopped = true
        engineRunning = false
        let observer = configObserver
        configObserver = nil
        lock.unlock()

        if let observer {
            NotificationCenter.default.removeObserver(observer)
        }
        guard allowHardwareOutput else { return }
        queue.async { [weak self] in
            guard let self else { return }
            self.stopAllPlayersOnQueue()
            self.engine?.stop()
            self.engine = nil
            self.players.removeAll()
            self.cache.removeAll()
            self.cacheOrder.removeAll()
        }
    }

    func snapshot() -> AudioTelemetry {
        lock.lock()
        defer { lock.unlock() }
        return AudioTelemetry(
            deviceAvailable: deviceAvailable,
            engineRunning: engineRunning,
            degradedNoDevice: degradedNoDevice,
            muted: muted,
            cuesReceived: cuesReceived,
            deviceOutputVoices: deviceOutputVoices,
            mutedSkips: mutedSkips,
            reason: reason)
    }

    private func isStoppedLocked() -> Bool {
        lock.lock()
        defer { lock.unlock() }
        return stopped
    }

    private func computeReasonLocked() -> String {
        if !allowHardwareOutput { return "benchmark-bypass" }
        if !deviceAvailable || !engineRunning { return "no-audio-device" }
        return muted ? "muted" : "active"
    }

    private func markUnavailableLocked() {
        lock.lock()
        deviceAvailable = false
        engineRunning = false
        degradedNoDevice = true
        reason = computeReasonLocked()
        lock.unlock()
    }

    private func setupEngineOnQueue() {
        guard allowHardwareOutput, !isStoppedLocked() else { return }
        guard let format else {
            markUnavailableLocked()
            return
        }

        let newEngine = AVAudioEngine()
        let outFormat = newEngine.outputNode.outputFormat(forBus: 0)
        guard outFormat.channelCount > 0 && outFormat.sampleRate > 0 else {
            markUnavailableLocked()
            return
        }

        var nodes: [AVAudioPlayerNode] = []
        nodes.reserveCapacity(Self.poolSize)
        for _ in 0..<Self.poolSize {
            let node = AVAudioPlayerNode()
            newEngine.attach(node)
            newEngine.connect(node, to: newEngine.mainMixerNode, format: format)
            nodes.append(node)
        }

        lock.lock()
        let currentlyMuted = muted
        lock.unlock()
        // App-level mix gain only; never alters macOS system volume.
        newEngine.mainMixerNode.outputVolume = currentlyMuted ? 0.0 : Self.activeMixVolume
        newEngine.prepare()

        do {
            try newEngine.start()
        } catch {
            for node in nodes {
                node.stop()
                newEngine.detach(node)
            }
            newEngine.stop()
            markUnavailableLocked()
            return
        }

        guard newEngine.isRunning else {
            newEngine.stop()
            markUnavailableLocked()
            return
        }

        let observer = NotificationCenter.default.addObserver(
            forName: .AVAudioEngineConfigurationChange, object: newEngine, queue: nil
        ) { [weak self] _ in
            self?.queue.async { [weak self] in
                self?.handleConfigurationChangeOnQueue()
            }
        }

        lock.lock()
        if stopped {
            lock.unlock()
            NotificationCenter.default.removeObserver(observer)
            for node in nodes { node.stop() }
            newEngine.stop()
            return
        }
        let previousObserver = configObserver
        configObserver = observer
        deviceAvailable = true
        engineRunning = true
        degradedNoDevice = false
        reason = computeReasonLocked()
        lock.unlock()

        if let previousObserver {
            NotificationCenter.default.removeObserver(previousObserver)
        }

        engine = newEngine
        players = nodes
        nextPlayer = 0
    }

    private func handleConfigurationChangeOnQueue() {
        guard allowHardwareOutput, !isStoppedLocked(), let engine else { return }
        let outFormat = engine.outputNode.outputFormat(forBus: 0)
        guard outFormat.channelCount > 0 && outFormat.sampleRate > 0 else {
            stopAllPlayersOnQueue()
            engine.stop()
            markUnavailableLocked()
            return
        }
        if !engine.isRunning {
            do {
                try engine.start()
            } catch {
                markUnavailableLocked()
                return
            }
        }
        lock.lock()
        let running = engine.isRunning
        deviceAvailable = running
        engineRunning = running
        degradedNoDevice = !running
        reason = computeReasonLocked()
        let currentlyMuted = muted
        lock.unlock()
        if running {
            engine.mainMixerNode.outputVolume = currentlyMuted ? 0.0 : Self.activeMixVolume
        }
    }

    private func playOnQueue(cues: [MediaCue], generation: Int) {
        guard !isStoppedLocked() else { return }

        if currentGeneration != generation {
            stopAllPlayersOnQueue()
            currentGeneration = generation
        }

        lock.lock()
        cuesReceived += cues.count
        let isMuted = muted
        let isAvailable = deviceAvailable
        if isMuted {
            mutedSkips += cues.count
        }
        lock.unlock()

        if isMuted { return }
        guard isAvailable, let engine, !players.isEmpty else { return }

        if !engine.isRunning {
            let outFormat = engine.outputNode.outputFormat(forBus: 0)
            guard outFormat.channelCount > 0 && outFormat.sampleRate > 0 else {
                markUnavailableLocked()
                return
            }
            do {
                try engine.start()
            } catch {
                markUnavailableLocked()
                return
            }
            guard engine.isRunning else {
                markUnavailableLocked()
                return
            }
            lock.lock()
            deviceAvailable = true
            engineRunning = true
            degradedNoDevice = false
            reason = computeReasonLocked()
            lock.unlock()
        }

        var outputCount = 0
        for cue in cues {
            guard engine.isRunning else { break }
            guard let buffer = bufferOnQueue(for: cue) else { continue }
            let clampedGain = cue.gain.isFinite ? min(1.0, max(0.0, cue.gain)) : 0.0
            let player = players[nextPlayer]
            nextPlayer = (nextPlayer + 1) % players.count
            player.stop()
            player.volume = Float(clampedGain)
            player.scheduleBuffer(buffer, at: nil, options: .interrupts, completionHandler: nil)
            player.play()
            if engine.isRunning && player.isPlaying {
                outputCount += 1
            }
        }

        if outputCount > 0 {
            lock.lock()
            deviceOutputVoices += outputCount
            lock.unlock()
        }
    }

    private func stopAllPlayersOnQueue() {
        for player in players {
            player.stop()
        }
    }

    private func bufferOnQueue(for cue: MediaCue) -> AVAudioPCMBuffer? {
        guard let format else { return nil }
        let clampedPitch = cue.pitch.isFinite ? min(4.0, max(0.25, cue.pitch)) : 1.0
        let rawFreq = Double(cue.freqHz) * clampedPitch
        let freqHz = max(60, min(8_000, Int(rawFreq.rounded())))
        let durationMs = max(15, min(1_500, cue.durationMs))
        let key = ToneKey(freqHz: freqHz, durationMs: durationMs)

        if let cached = cache[key] {
            return cached
        }

        let frameCount = max(1, Int((Double(durationMs) * Self.sampleRate / 1000.0).rounded()))
        guard let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: AVAudioFrameCount(frameCount)),
            let channel = buffer.floatChannelData?[0]
        else { return nil }
        buffer.frameLength = AVAudioFrameCount(frameCount)

        let envelopeFrames = min(frameCount / 2, Int((0.005 * Self.sampleRate).rounded()))
        let omega = 2.0 * Double.pi * Double(freqHz) / Self.sampleRate
        let amplitude = 0.45

        for i in 0..<frameCount {
            let env: Double
            if envelopeFrames > 0 && i < envelopeFrames {
                env = Double(i) / Double(envelopeFrames)
            } else if envelopeFrames > 0 && i >= frameCount - envelopeFrames {
                env = Double(frameCount - 1 - i) / Double(envelopeFrames)
            } else {
                env = 1.0
            }
            channel[i] = Float(sin(omega * Double(i)) * amplitude * env)
        }

        if cache.count >= Self.maxCachedBuffers, !cacheOrder.isEmpty {
            let evicted = cacheOrder.removeFirst()
            cache.removeValue(forKey: evicted)
        }
        cache[key] = buffer
        cacheOrder.append(key)
        return buffer
    }
}
