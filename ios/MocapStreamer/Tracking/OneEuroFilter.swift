import Foundation

/// Lightweight, allocation-free One Euro Filter (Casiez et al., CHI 2012).
/// Reduces jitter when stationary while preserving low-latency responsiveness during fast movement.
struct OneEuroFilter {
    private let minCutoff: Double
    private let beta: Double
    private let dCutoff: Double

    private var lastTime: Double?
    private var lastValue: Double = 0
    private var lastDerivative: Double = 0

    /// - Parameters:
    ///   - minCutoff: Minimum cutoff frequency (Hz). Lower = smoother when still.
    ///   - beta: Speed coefficient. Higher = less lag on rapid movements.
    ///   - dCutoff: Cutoff frequency (Hz) for derivative smoothing.
    init(minCutoff: Double = 1.8, beta: Double = 0.08, dCutoff: Double = 1.0) {
        self.minCutoff = minCutoff
        self.beta = beta
        self.dCutoff = dCutoff
    }

    mutating func reset() {
        lastTime = nil
        lastValue = 0
        lastDerivative = 0
    }

    mutating func filter(value: Double, timestamp: Double) -> Double {
        guard let prevTime = lastTime else {
            lastTime = timestamp
            lastValue = value
            lastDerivative = 0
            return value
        }

        let dt = timestamp - prevTime
        guard dt > 1e-5 else {
            return lastValue
        }

        let rawDerivative = (value - lastValue) / dt
        let alphaD = Self.alpha(cutoff: dCutoff, dt: dt)
        let smoothedDerivative = alphaD * rawDerivative + (1.0 - alphaD) * lastDerivative

        let dynamicCutoff = minCutoff + beta * abs(smoothedDerivative)
        let alphaX = Self.alpha(cutoff: dynamicCutoff, dt: dt)
        let filteredValue = alphaX * value + (1.0 - alphaX) * lastValue

        lastTime = timestamp
        lastValue = filteredValue
        lastDerivative = smoothedDerivative
        return filteredValue
    }

    private static func alpha(cutoff: Double, dt: Double) -> Double {
        let tau = 1.0 / (2.0 * Double.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)
    }
}

/// Composite One Euro Filter for face orientation and position (tuned for low-latency aim).
struct FaceFilterBank {
    private var yaw = OneEuroFilter(minCutoff: 2.5, beta: 0.18)
    private var pitch = OneEuroFilter(minCutoff: 2.5, beta: 0.18)
    private var roll = OneEuroFilter(minCutoff: 2.2, beta: 0.15)
    private var x = OneEuroFilter(minCutoff: 2.8, beta: 0.22)
    private var y = OneEuroFilter(minCutoff: 2.8, beta: 0.22)
    private var size = OneEuroFilter(minCutoff: 1.8, beta: 0.10)

    mutating func reset() {
        yaw.reset()
        pitch.reset()
        roll.reset()
        x.reset()
        y.reset()
        size.reset()
    }

    mutating func filter(_ raw: FacePayload, timestamp: Double) -> FacePayload {
        guard raw.detected else { return raw }
        return FacePayload(
            detected: true,
            yaw: yaw.filter(value: raw.yaw, timestamp: timestamp),
            pitch: pitch.filter(value: raw.pitch, timestamp: timestamp),
            roll: roll.filter(value: raw.roll, timestamp: timestamp),
            x: x.filter(value: raw.x, timestamp: timestamp),
            y: y.filter(value: raw.y, timestamp: timestamp),
            size: size.filter(value: raw.size, timestamp: timestamp),
            conf: raw.conf
        )
    }
}

/// Composite One Euro Filter for a single hand/LED slot (low-latency response).
struct HandFilterBank {
    private var x = OneEuroFilter(minCutoff: 3.5, beta: 0.30)
    private var y = OneEuroFilter(minCutoff: 3.5, beta: 0.30)
    private var wristX = OneEuroFilter(minCutoff: 3.5, beta: 0.30)
    private var wristY = OneEuroFilter(minCutoff: 3.5, beta: 0.30)
    private var size = OneEuroFilter(minCutoff: 2.2, beta: 0.15)
    private var pinch = OneEuroFilter(minCutoff: 3.0, beta: 0.22)
    private var openness = OneEuroFilter(minCutoff: 2.6, beta: 0.18)

    mutating func reset() {
        x.reset()
        y.reset()
        wristX.reset()
        wristY.reset()
        size.reset()
        pinch.reset()
        openness.reset()
    }

    mutating func filter(_ raw: HandPayload, timestamp: Double) -> HandPayload {
        HandPayload(
            side: raw.side,
            x: x.filter(value: raw.x, timestamp: timestamp),
            y: y.filter(value: raw.y, timestamp: timestamp),
            wristX: wristX.filter(value: raw.wristX, timestamp: timestamp),
            wristY: wristY.filter(value: raw.wristY, timestamp: timestamp),
            size: size.filter(value: raw.size, timestamp: timestamp),
            pinch: pinch.filter(value: raw.pinch, timestamp: timestamp),
            openness: openness.filter(value: raw.openness, timestamp: timestamp),
            conf: raw.conf
        )
    }
}
