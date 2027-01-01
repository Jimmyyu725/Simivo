import Cocoa
import MetalKit

struct MapUniform {
    var center, viewport: SIMD2<Float>
    var zoom, scale, extent, mode: Float
    var fog, health, crowd, jam: Float
    var box, ping: SIMD4<Float>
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

final class Renderer {
    let device: MTLDevice
    let view: MTKView
    private let queue: MTLCommandQueue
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
        terrain = try pipeline("fullPlane", "ground", false)
        markers = try pipeline("markers", "dotInk", true)
        overlay = try pipeline("fullPlane", "overlay", true)
        device = d
        queue = q
        view = MTKView(frame: .zero, device: d)
        view.colorPixelFormat = .bgra8Unorm
        view.framebufferOnly = !allowReadback
        view.isPaused = true
        view.autoResizeDrawable = true
        precondition(MemoryLayout<MapUniform>.stride == 80)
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
    }
    func prepare(_ packet: Packet, _ uniforms: MapUniform, capture: Bool) -> Submission? {
        guard let pass = view.currentRenderPassDescriptor, let drawable = view.currentDrawable,
            let buffer = queue.makeCommandBuffer(), let enc = buffer.makeRenderCommandEncoder(descriptor: pass)
        else { return nil }
        var u = uniforms
        let bytes = MemoryLayout<MapUniform>.stride
        enc.setRenderPipelineState(terrain)
        enc.setFragmentBytes(&u, length: bytes, index: 0)
        enc.setFragmentBuffer(packet.field, offset: 0, index: 1)
        enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
        enc.setRenderPipelineState(markers)
        enc.setVertexBuffer(packet.points, offset: 0, index: 0)
        enc.setVertexBytes(&u, length: bytes, index: 1)
        // City exports the vehicle prefix first. Paint it over pedestrians at all zoom levels.
        let cars = packet.info.scene == "city" ? packet.info.count / 10 : 0
        if packet.info.markers > cars {
            enc.drawPrimitives(type: .point, vertexStart: cars, vertexCount: packet.info.markers - cars)
        }
        if cars > 0 {
            enc.drawPrimitives(type: .point, vertexStart: 0, vertexCount: cars)
        }
        if u.box.z > 0 || u.ping.z > 0 {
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
        return Submission(buffer: buffer, drawable: drawable, capture: copy)
    }
}
