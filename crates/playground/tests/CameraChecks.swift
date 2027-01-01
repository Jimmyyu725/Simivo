import Cocoa

@main
struct CameraChecks {
    static func main() throws {
        for extent: CGFloat in [2048, 3200] {
            for size in [CGSize(width: 720, height: 542), CGSize(width: 952, height: 652)] {
                var cam = Camera(size: size)
                cam.reset(extent, whole: true)
                let start = cam.screen(.zero)
                let end = cam.screen(CGPoint(x: extent, y: extent))
                precondition(start.x >= 17 && start.y >= 17 && end.x < size.width && end.y < size.height)
                let maxCorner = cam.clipped(CGPoint(x: size.width, y: size.height))
                precondition(maxCorner[0] < extent && maxCorner[1] < extent)
                cam.reset(extent)
                let point = CGPoint(x: size.width * 0.44, y: size.height * 0.35)
                let origin = cam.world(point)
                cam.scale(1.6, at: point)
                let check = cam.screen(origin)
                precondition(abs(check.x - point.x) + abs(check.y - point.y) < 0.001)
                let x = cam.center.x
                cam.pan(27, 0)
                precondition(cam.center.x > x)
                cam.scale(0.00001, at: point)
                precondition(cam.zoom == cam.fit)
            }
        }
        let good = try Options(["tool", "--scene", "battle", "--count", "50000", "--dense"])
        precondition(good.scenario.count == 50000 && good.scenario.dense)
        for bad in [
            ["--scene", "battle", "--count", "49999"], ["--scene", "city", "--count", "4095"],
            ["--benchmark", "test", "--frames", "360"], ["--smoke", "test", "--frames", "239"],
        ] {
            if (try? Options(["tool"] + bad)) != nil { fatalError("Unexpected valid arguments") }
        }
        print("OK: camera fit, bounds, zoom anchor, pan and argument guards")
    }
}
