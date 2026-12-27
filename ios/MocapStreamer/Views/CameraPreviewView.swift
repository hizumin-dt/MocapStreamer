import AVFoundation
import SwiftUI

/// Hardware-accelerated camera preview backed directly by AVCaptureVideoPreviewLayer.
struct CameraPreviewView: UIViewRepresentable {
    let session: AVCaptureSession
    let mirrorPreview: Bool

    func makeUIView(context: Context) -> PreviewContainerView {
        let view = PreviewContainerView()
        view.backgroundColor = .black
        view.previewLayer.session = session
        view.previewLayer.videoGravity = .resizeAspect
        configureConnection(for: view.previewLayer)
        return view
    }

    func updateUIView(_ uiView: PreviewContainerView, context: Context) {
        if uiView.previewLayer.session !== session {
            uiView.previewLayer.session = session
        }
        configureConnection(for: uiView.previewLayer)
    }

    private func configureConnection(for layer: AVCaptureVideoPreviewLayer) {
        guard let connection = layer.connection else { return }
        if #available(iOS 17.0, *) {
            if connection.isVideoRotationAngleSupported(90) {
                connection.videoRotationAngle = 90
            }
        } else if connection.isVideoOrientationSupported {
            connection.videoOrientation = .portrait
        }
        if connection.isVideoMirroringSupported {
            connection.automaticallyAdjustsVideoMirroring = false
            connection.isVideoMirrored = mirrorPreview
        }
    }
}

final class PreviewContainerView: UIView {
    override class var layerClass: AnyClass {
        AVCaptureVideoPreviewLayer.self
    }

    var previewLayer: AVCaptureVideoPreviewLayer {
        layer as! AVCaptureVideoPreviewLayer
    }
}

/// Single-pass Canvas overlay visualizing detected face orientation and hand positions.
struct TrackingOverlayView: View {
    let face: FacePayload
    let hands: [HandPayload]

    var body: some View {
        Canvas { context, size in
            // Draw face indicator & gaze vector
            if face.detected {
                let cx = face.x * size.width
                let cy = face.y * size.height
                let boxSide = max(44, face.size * size.height)
                let rect = CGRect(
                    x: cx - boxSide * 0.5,
                    y: cy - boxSide * 0.5,
                    width: boxSide,
                    height: boxSide
                )

                let facePath = Path(roundedRect: rect, cornerRadius: 10)
                context.stroke(facePath, with: .color(.cyan.opacity(0.85)), lineWidth: 2)

                // Direction vector derived from calibrated yaw & pitch
                let yawScale = max(-1.0, min(1.0, face.yaw / 45.0))
                let pitchScale = max(-1.0, min(1.0, face.pitch / 35.0))
                let vectorLen = boxSide * 0.65
                let tip = CGPoint(
                    x: cx + yawScale * vectorLen,
                    y: cy - pitchScale * vectorLen
                )

                var gazePath = Path()
                gazePath.move(to: CGPoint(x: cx, y: cy))
                gazePath.addLine(to: tip)
                context.stroke(gazePath, with: .color(.yellow), lineWidth: 3)

                let tipDot = Path(ellipseIn: CGRect(x: tip.x - 4.5, y: tip.y - 4.5, width: 9, height: 9))
                context.fill(tipDot, with: .color(.yellow))
            }

            // Draw connecting line when both LEDs are detected
            let ledHands = hands.filter { $0.side.hasPrefix("led_") }
            if ledHands.count >= 2 {
                var linkPath = Path()
                linkPath.move(to: CGPoint(x: ledHands[0].x * size.width, y: ledHands[0].y * size.height))
                linkPath.addLine(to: CGPoint(x: ledHands[1].x * size.width, y: ledHands[1].y * size.height))
                context.stroke(linkPath, with: .color(.yellow.opacity(0.85)), lineWidth: 2)
            }

            // Draw detected LED marker or Vision hand pose
            for hand in hands {
                let px = hand.x * size.width
                let py = hand.y * size.height

                if hand.side.hasPrefix("led_") {
                    let markerColor: Color = hand.side == "led_left" ? .mint : .green
                    let radius = 14.0 + hand.size * 22.0
                    let ring = Path(
                        ellipseIn: CGRect(
                            x: px - radius,
                            y: py - radius,
                            width: radius * 2,
                            height: radius * 2
                        )
                    )
                    context.stroke(ring, with: .color(markerColor), lineWidth: 3)

                    var crosshair = Path()
                    crosshair.move(to: CGPoint(x: px - radius - 8, y: py))
                    crosshair.addLine(to: CGPoint(x: px + radius + 8, y: py))
                    crosshair.move(to: CGPoint(x: px, y: py - radius - 8))
                    crosshair.addLine(to: CGPoint(x: px, y: py + radius + 8))
                    context.stroke(crosshair, with: .color(markerColor.opacity(0.85)), lineWidth: 1.5)

                    let centerDot = Path(ellipseIn: CGRect(x: px - 5, y: py - 5, width: 10, height: 10))
                    context.fill(centerDot, with: .color(markerColor))
                    continue
                }

                let wx = hand.wristX * size.width
                let wy = hand.wristY * size.height

                let isPinching = hand.pinch >= 0.65
                let baseColor: Color = hand.side.hasPrefix("left") ? .mint : .orange
                let activeColor: Color = isPinching ? .pink : baseColor

                var bone = Path()
                bone.move(to: CGPoint(x: wx, y: wy))
                bone.addLine(to: CGPoint(x: px, y: py))
                context.stroke(bone, with: .color(activeColor.opacity(0.9)), lineWidth: 3)

                let wristDot = Path(ellipseIn: CGRect(x: wx - 5, y: wy - 5, width: 10, height: 10))
                context.fill(wristDot, with: .color(.white.opacity(0.85)))

                let outerRadius = 12.0 + hand.openness * 14.0
                let ring = Path(
                    ellipseIn: CGRect(
                        x: px - outerRadius,
                        y: py - outerRadius,
                        width: outerRadius * 2,
                        height: outerRadius * 2
                    )
                )
                context.stroke(ring, with: .color(activeColor), lineWidth: isPinching ? 3.5 : 2.0)

                let palmDot = Path(ellipseIn: CGRect(x: px - 6, y: py - 6, width: 12, height: 12))
                context.fill(palmDot, with: .color(activeColor))
            }
        }
        .allowsHitTesting(false)
    }
}
