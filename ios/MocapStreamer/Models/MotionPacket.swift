import Foundation

/// Tracking frequency optimization preset.
/// Camera capture runs at 60Hz, while Vision inference is scheduled according to the preset
/// to balance latency, battery life, and thermal headroom.
enum PerformancePreset: String, CaseIterable, Identifiable, Codable {
    case ultraLight = "ultra_light"
    case balanced = "balanced"
    case full60Hz = "full_60hz"

    var id: String { rawValue }

    var displayName: String {
        switch self {
        case .ultraLight: return "省電力 (20/15Hz)"
        case .balanced:   return "バランス (交互30Hz)"
        case .full60Hz:   return "フル60Hz"
        }
    }

    var shortDescription: String {
        switch self {
        case .ultraLight:
            return "フレームを間引き、長時間プレイでも発熱を抑制"
        case .balanced:
            return "奇数/偶数フレームで顔と手を交互推論（推奨）"
        case .full60Hz:
            return "毎フレーム顔と手を両方推論（低遅延・高負荷）"
        }
    }
}

/// Top-level UDP JSON packet sent from iPhone to PC.
struct MotionPacket: Codable, Sendable {
    let v: Int
    let seq: UInt64
    let ts: Double
    let fps: Double
    let face: FacePayload
    let hands: [HandPayload]
}

/// Face orientation and normalized screen-space position.
/// Coordinate system: (0, 0) = top-left, (1, 1) = bottom-right.
/// Angles are in degrees relative to neutral calibration:
/// - yaw:   + right, - left
/// - pitch: + up,    - down
/// - roll:  + clockwise (right ear down), - counter-clockwise
struct FacePayload: Codable, Sendable, Equatable {
    let detected: Bool
    let yaw: Double
    let pitch: Double
    let roll: Double
    let x: Double
    let y: Double
    let size: Double
    let conf: Double

    static let empty = FacePayload(
        detected: false,
        yaw: 0,
        pitch: 0,
        roll: 0,
        x: 0.5,
        y: 0.5,
        size: 0,
        conf: 0
    )
}

/// Hand normalized position and lightweight gesture signals.
/// Coordinate system: (0, 0) = top-left, (1, 1) = bottom-right.
struct HandPayload: Codable, Sendable, Equatable, Identifiable {
    let side: String
    let x: Double
    let y: Double
    let wristX: Double
    let wristY: Double
    let size: Double
    let pinch: Double
    let openness: Double
    let conf: Double

    var id: String { side }

    enum CodingKeys: String, CodingKey {
        case side
        case x
        case y
        case wristX = "wrist_x"
        case wristY = "wrist_y"
        case size
        case pinch
        case openness
        case conf
    }
}

/// Snapshot throttled (~20Hz) for SwiftUI HUD and overlay rendering so UI never blocks 60Hz capture.
struct TrackingTelemetry: Sendable {
    var captureFPS: Double = 0
    var inferenceMs: Double = 0
    var activeResolution: String = "-"
    var effectivePreset: PerformancePreset = .balanced
    var thermalWarning: Bool = false
    var thermalLabel: String = "正常"
    var face: FacePayload = .empty
    var hands: [HandPayload] = []
}

/// Hand tracking backend: ultra-fast YCbCr green LED detector vs. Vision AI hand pose.
enum HandTrackingMode: String, CaseIterable, Identifiable, Codable {
    case greenLED = "green_led"
    case vision = "vision"

    var id: String { rawValue }

    var displayName: String {
        switch self {
        case .greenLED: return "緑LED（超軽量60Hz）"
        case .vision:   return "AI手検出（素手用）"
        }
    }
}

/// Configuration shared between UI and the 60Hz capture pipeline.
struct TrackerConfig: Sendable, Equatable, Codable {
    var preset: PerformancePreset = .balanced
    var handMode: HandTrackingMode = .greenLED
    var maxHands: Int = 2
    var useFrontCamera: Bool = true
    var mirrorFrontCamera: Bool = true
    var enableSmoothing: Bool = true
    var autoThermalThrottle: Bool = true
    var emitEveryCameraFrame: Bool = false

    // Green LED detector tuning (YCbCr full-range thresholds)
    var ledGreenThreshold: Double = 42.0   // min (128 - Cb) + (128 - Cr)
    var ledMinBrightness: Double = 110.0   // min Y luminance (0...255)

    // User-adjustable axis controls
    var invertHandX: Bool = false
    var invertHandY: Bool = false
    var swapHandXY: Bool = false
    var invertFaceYaw: Bool = false
    var invertFacePitch: Bool = false
    var invertFaceRoll: Bool = false
    var invertFaceX: Bool = false
    var invertFaceY: Bool = false

    mutating func resetAxes() {
        invertHandX = false
        invertHandY = false
        swapHandXY = false
        invertFaceYaw = false
        invertFacePitch = false
        invertFaceRoll = false
        invertFaceX = false
        invertFaceY = false
    }

    private static let storageKey = "MocapStreamer.TrackerConfig.v2"

    static func load() -> TrackerConfig {
        guard let data = UserDefaults.standard.data(forKey: storageKey),
              let decoded = try? JSONDecoder().decode(TrackerConfig.self, from: data) else {
            return TrackerConfig()
        }
        return decoded
    }

    func save() {
        if let data = try? JSONEncoder().encode(self) {
            UserDefaults.standard.set(data, forKey: Self.storageKey)
        }
    }
}
