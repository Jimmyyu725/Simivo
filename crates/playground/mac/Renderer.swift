import Cocoa
import MetalKit

struct MapUniform {
    var center, viewport: SIMD2<Float>
    var zoom, scale, extent, mode: Float
    var fog, health, crowd, jam: Float
    var box, ping: SIMD4<Float>
    var alpha: Float
    var slots, trace, dense: UInt32
    var ack: SIMD4<Float>
}
struct Capture {
    let storage: MTLBuffer
    let width, height, stride: Int
    func image() -> CGImage? {
        let bytes = Data(bytes: storage.contents(), count: stride * height)
        guard let provider = CGDataProvider(data: bytes as CFData) else { return nil }
        return CGImage(
            width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: stride,
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: [
                .byteOrder32Little,
                CGBitmapInfo(rawValue: CGImageAlphaInfo.premultipliedFirst.rawValue),
            ],
            provider: provider, decode: nil, shouldInterpolate: false, intent: .defaultIntent)
    }
}

struct Flash {
    let packet: Packet
    let born: UInt64
    var drawn = false
}

final class Renderer {
    let device: MTLDevice
    let view: MTKView
    private let queue: MTLCommandQueue
    private let probePipeline: MTLComputePipelineState
    private let nullProbe: MTLBuffer
    private let terrain, markers, overlay: MTLRenderPipelineState
    init(allowReadback: Bool) throws {
        guard let d = MTLCreateSystemDefaultDevice(),
            let q = d.makeCommandQueue(),
            let url = Bundle.main.url(forResource: "Map", withExtension: "metallib")
        else {
            throw problem("需要 Metal 设备及 Map.metallib")
        }
        let lib = try d.makeLibrary(URL: url)
        func pipeline(_ vert: String, _ frag: String, _ alpha: Bool) throws -> MTLRenderPipelineState {
            let p = MTLRenderPipelineDescriptor()
            p.vertexFunction = lib.makeFunction(name: vert)
            p.fragmentFunction = lib.makeFunction(name: frag)
            let c = p.colorAttachments[0]!
            c.pixelFormat = .bgra8Unorm
            c.isBlendingEnabled = alpha
            c.sourceRGBBlendFactor = .sourceAlpha
            c.destinationRGBBlendFactor = .oneMinusSourceAlpha
            c.sourceAlphaBlendFactor = .one
            c.destinationAlphaBlendFactor = .oneMinusSourceAlpha
            return try d.makeRenderPipelineState(descriptor: p)
        }
        guard let compute = lib.makeFunction(name: "resolveProbes") else { throw problem("缺少运动采样着色器") }
        probePipeline = try d.makeComputePipelineState(function: compute)
        terrain = try pipeline("fullPlane", "ground", false)
        markers = try pipeline("markers", "dotInk", true)
        overlay = try pipeline("fullPlane", "overlay", true)
        device = d
        queue = q
        guard let scratch = d.makeBuffer(length: 128, options: .storageModeShared) else {
            throw problem("Metal 采样器初始化失败")
        }
        nullProbe = scratch
        view = MTKView(frame: .zero, device: d)
        view.colorPixelFormat = .bgra8Unorm
        view.framebufferOnly = !allowReadback
        view.isPaused = true
        view.autoResizeDrawable = true
        precondition(MemoryLayout<MapUniform>.stride == 112)
    }

    func followDisplay(_ screen: NSScreen?) {
        let maximum = screen?.maximumFramesPerSecond ?? 0
        let target = maximum > 0 ? maximum : 60
        if view.preferredFramesPerSecond != target {
            view.preferredFramesPerSecond = target
        }
    }

    struct Submission {
        let buffer: MTLCommandBuffer
        let drawable: CAMetalDrawable
        let capture: Capture?
        let probe: MTLBuffer?
    }
    func prepare(
        _ packet: Packet, pair: Packet, _ uniforms: MapUniform, capture: Bool, flashes: [Flash], now: UInt64
    ) -> Submission? {
        guard let pass = view.currentRenderPassDescriptor, let drawable = view.currentDrawable,
            let buffer = queue.makeCommandBuffer()
        else { return nil }
        var u = uniforms
        let bytes = MemoryLayout<MapUniform>.stride
        var probe: MTLBuffer?
        if u.trace != 0 {
            guard let dst = device.makeBuffer(length: 8 * 16, options: .storageModeShared),
                let compute = buffer.makeComputeCommandEncoder()
            else { return nil }
            probe = dst
            compute.setComputePipelineState(probePipeline)
            compute.setBuffer(packet.points, offset: 0, index: 0)
            compute.setBytes(&u, length: bytes, index: 1)
            compute.setBuffer(packet.motion, offset: 0, index: 2)
            compute.setBuffer(dst, offset: 0, index: 3)
            compute.setBuffer(packet.field, offset: 0, index: 4)
            compute.setBuffer(pair.points, offset: 0, index: 5)
            compute.setBuffer(pair.motion, offset: 0, index: 6)
            let eight = MTLSize(width: 8, height: 1, depth: 1)
            compute.dispatchThreads(eight, threadsPerThreadgroup: eight)
            compute.endEncoding()
        }
        guard let enc = buffer.makeRenderCommandEncoder(descriptor: pass) else { return nil }
        enc.setRenderPipelineState(terrain)
        enc.setFragmentBytes(&u, length: bytes, index: 0)
        enc.setFragmentBuffer(packet.field, offset: 0, index: 1)
        enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
        enc.setRenderPipelineState(markers)
        enc.setVertexBuffer(packet.points, offset: 0, index: 0)
        enc.setVertexBytes(&u, length: bytes, index: 1)
        enc.setVertexBuffer(packet.motion, offset: 0, index: 2)
        enc.setVertexBuffer(probe ?? nullProbe, offset: 0, index: 3)
        enc.setVertexBuffer(packet.field, offset: 0, index: 4)
        enc.setVertexBuffer(pair.points, offset: 0, index: 5)
        enc.setVertexBuffer(pair.motion, offset: 0, index: 6)
        // City exports vehicles first; Evacuation exports rescuers first.
        // Paint the priority prefix over the crowd at all zoom levels.
        let end = packet.info.markers - packet.info.hits
        let topPrefix =
            packet.info.scene == "city"
            ? packet.info.count / 10
            : (packet.info.scene == "evacuation" ? max(0, min(packet.info.alive.first ?? 0, end)) : 0)
        if end > topPrefix {
            enc.drawPrimitives(type: .point, vertexStart: topPrefix, vertexCount: end - topPrefix)
        }
        if topPrefix > 0 {
            enc.drawPrimitives(type: .point, vertexStart: 0, vertexCount: topPrefix)
        }
        // Flashes are occurrence events, not actors. A batch is appended only
        // once at publication, regardless of how many times the frame is shown.
        for flash in flashes {
            let batch = flash.packet
            var fx = u
            fx.ack.z = max(0.18, 1 - Float(now - flash.born) / 85_000_000)
            enc.setVertexBytes(&fx, length: bytes, index: 1)
            enc.setVertexBuffer(batch.points, offset: 0, index: 0)
            enc.setVertexBuffer(batch.motion, offset: 0, index: 2)
            enc.drawPrimitives(
                type: .point, vertexStart: batch.info.markers - batch.info.hits,
                vertexCount: batch.info.hits)
        }
        if u.box.z > 0 || u.ping.z > 0 || u.ack.x > 0 {
            enc.setRenderPipelineState(overlay)
            enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
        }
        enc.endEncoding()
        var copy: Capture?
        if capture {
            let image = drawable.texture
            let w = image.width
            let h = image.height
            let row = ((w * 4 + 255) / 256) * 256
            if let dst = device.makeBuffer(length: row * h, options: .storageModeShared),
                let blit = buffer.makeBlitCommandEncoder()
            {
                blit.copy(
                    from: image, sourceSlice: 0, sourceLevel: 0, sourceOrigin: MTLOrigin(x: 0, y: 0, z: 0),
                    sourceSize: MTLSize(width: w, height: h, depth: 1), to: dst, destinationOffset: 0,
                    destinationBytesPerRow: row, destinationBytesPerImage: row * h)
                blit.endEncoding()
                copy = Capture(storage: dst, width: w, height: h, stride: row)
            }
        }
        return Submission(buffer: buffer, drawable: drawable, capture: copy, probe: probe)
    }
}
