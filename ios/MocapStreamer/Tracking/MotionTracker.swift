import AVFoundation
import CoreMedia
import Foundation
import Vision
import os

/// Main-actor coordinator bridging the 60Hz camera/Vision pipeline and UDP streamer to SwiftUI.
@MainActor
final class MotionTracker: ObservableObject {
    @Published var telemetry = TrackingTelemetry()
    @Published var networkStats = NetworkStats()
    @Published var config: TrackerConfig {
        didSet {
            config.save()
            pipeline.updateConfig(config)
            if oldValue.useFrontCamera != config.useFrontCamera {
                pipeline.switchCamera(useFront: config.useFrontCamera)
            }
        }
    }
    @Published var isCameraRunning = false
    @Published var isCalibrated = false
    @Published var permissionError: String?

    let captureSession: AVCaptureSession

    private let pipeline: CapturePipeline
    private let udpStreamer = UDPStreamer()

    init() {
        let initialConfig = TrackerConfig.load()
        let session = AVCaptureSession()
        self.config = initialConfig
        self.captureSession = session
        self.pipeline = CapturePipeline(session: session, initialConfig: initialConfig)

        let streamer = self.udpStreamer
        pipeline.onPacket = { packet in
            streamer.send(packet)
        }

        pipeline.onTelemetry = { [weak self] snapshot in
            Task { @MainActor [weak self] in
                self?.telemetry = snapshot
            }
        }

        pipeline.onCameraState = { [weak self] running, error in
            Task { @MainActor [weak self] in
                self?.isCameraRunning = running
                self?.permissionError = error
            }
        }

        udpStreamer.setStatsHandler { [weak self] stats in
            Task { @MainActor [weak self] in
                self?.networkStats = stats
            }
        }
    }

    func startCamera() {
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            permissionError = nil
            pipeline.start()
        case .notDetermined:
            AVCaptureDevice.requestAccess(for: .video) { [weak self] granted in
                Task { @MainActor [weak self] in
                    guard let self else { return }
                    if granted {
                        self.permissionError = nil
                        self.pipeline.start()
                    } else {
                        self.permissionError = "カメラのアクセス権限が拒否されています。設定アプリから許可してください。"
                    }
                }
            }
        default:
            permissionError = "カメラのアクセス権限がありません。設定 > MocapStreamer からカメラを許可してください。"
        }
    }

    func stopCamera() {
        pipeline.stop()
    }

    func startStreaming(host: String, port: UInt16) {
        udpStreamer.start(host: host, port: port)
    }

    func stopStreaming() {
        udpStreamer.stop()
    }

    func calibrateNeutralHeadPose() {
        pipeline.calibrateNeutralHeadPose()
        isCalibrated = true
    }

    func resetCalibration() {
        pipeline.resetCalibration()
        isCalibrated = false
    }
}

// MARK: - Background 60Hz Capture + Vision Pipeline

/// Isolated off-main-actor worker that owns AVFoundation capture configuration and Vision execution.
private final class CapturePipeline: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate, @unchecked Sendable {
    private let session: AVCaptureSession
    private let sessionQueue = DispatchQueue(label: "com.mocapstreamer.session", qos: .userInitiated)
    private let captureQueue = DispatchQueue(label: "com.mocapstreamer.capture", qos: .userInteractive)

    private let videoOutput = AVCaptureVideoDataOutput()
    private var activeInput: AVCaptureDeviceInput?
    private var isConfigured = false

    // Reused Vision requests to avoid per-frame allocations
    private let faceRequest: VNDetectFaceRectanglesRequest = {
        let req = VNDetectFaceRectanglesRequest()
        req.revision = VNDetectFaceRectanglesRequestRevision3
        return req
    }()

    private let handRequest: VNDetectHumanHandPoseRequest = {
        let req = VNDetectHumanHandPoseRequest()
        req.maximumHandCount = 2
        return req
    }()

    private lazy var faceOnlyRequests: [VNRequest] = [faceRequest]
    private lazy var handOnlyRequests: [VNRequest] = [handRequest]
    private lazy var bothRequests: [VNRequest] = [faceRequest, handRequest]
    private let emptyVisionOptions: [VNImageOption: Any] = [:]

    private let configLock = OSAllocatedUnfairLock<TrackerConfig>(initialState: TrackerConfig())

    // Pipeline state (accessed strictly on captureQueue)
    private var frameCounter: UInt64 = 0
    private var packetSeq: UInt64 = 0
    private var activeResolutionLabel: String = "-"

    private var latestRawFace: FacePayload = .empty
    private var latestFilteredFace: FacePayload = .empty
    private var latestHands: [HandPayload] = []

    // Neutral head pose calibration offsets (degrees)
    private var neutralYaw: Double = 0
    private var neutralPitch: Double = 0
    private var neutralRoll: Double = 0
    private var pendingCalibration = false

    // Smoothing filters
    private var faceFilter = FaceFilterBank()
    private var handFilters: [String: HandFilterBank] = [:]

    // FPS & telemetry timing
    private var fpsWindowCount: Int = 0
    private var fpsWindowStart: CFAbsoluteTime = CFAbsoluteTimeGetCurrent()
    private var measuredCaptureFPS: Double = 0
    private var smoothedInferenceMs: Double = 0
    private var lastTelemetryPublish: CFAbsoluteTime = 0

    var onPacket: (@Sendable (MotionPacket) -> Void)?
    var onTelemetry: (@Sendable (TrackingTelemetry) -> Void)?
    var onCameraState: (@Sendable (Bool, String?) -> Void)?

    init(session: AVCaptureSession, initialConfig: TrackerConfig) {
        self.session = session
        super.init()
        configLock.withLock { $0 = initialConfig }
    }

    func updateConfig(_ newConfig: TrackerConfig) {
        configLock.withLock { $0 = newConfig }
        captureQueue.async { [weak self] in
            self?.handRequest.maximumHandCount = max(1, min(2, newConfig.maxHands))
        }
    }

    func calibrateNeutralHeadPose() {
        captureQueue.async { [weak self] in
            self?.pendingCalibration = true
        }
    }

    func resetCalibration() {
        captureQueue.async { [weak self] in
            guard let self else { return }
            self.neutralYaw = 0
            self.neutralPitch = 0
            self.neutralRoll = 0
            self.pendingCalibration = false
            self.faceFilter.reset()
        }
    }

    func start() {
        sessionQueue.async { [weak self] in
            guard let self else { return }
            if !self.isConfigured {
                let useFront = self.configLock.withLock { $0.useFrontCamera }
                guard self.configureSessionOnQueue(useFront: useFront) else { return }
                self.isConfigured = true
            }
            if !self.session.isRunning {
                self.session.startRunning()
                self.onCameraState?(true, nil)
            }
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in
            guard let self else { return }
            if self.session.isRunning {
                self.session.stopRunning()
                self.onCameraState?(false, nil)
            }
        }
    }

    func switchCamera(useFront: Bool) {
        sessionQueue.async { [weak self] in
            guard let self, self.isConfigured else { return }
            let wasRunning = self.session.isRunning
            if wasRunning {
                self.session.stopRunning()
            }
            _ = self.configureSessionOnQueue(useFront: useFront)
            self.captureQueue.async { [weak self] in
                self?.faceFilter.reset()
                self?.handFilters.removeAll()
            }
            if wasRunning {
                self.session.startRunning()
            }
        }
    }

    private func configureSessionOnQueue(useFront: Bool) -> Bool {
        let position: AVCaptureDevice.Position = useFront ? .front : .back
        let discovery = AVCaptureDevice.DiscoverySession(
            deviceTypes: [.builtInWideAngleCamera],
            mediaType: .video,
            position: position
        )

        guard let device = discovery.devices.first ?? AVCaptureDevice.default(for: .video) else {
            onCameraState?(false, "利用可能なカメラが見つかりませんでした。")
            return false
        }

        session.beginConfiguration()
        defer { session.commitConfiguration() }

        // Use inputPriority so activeFormat + 60fps duration are respected without preset override
        session.sessionPreset = .inputPriority

        if let existingInput = activeInput {
            session.removeInput(existingInput)
            activeInput = nil
        }

        do {
            let input = try AVCaptureDeviceInput(device: device)
            guard session.canAddInput(input) else {
                onCameraState?(false, "カメラ入力を追加できませんでした。")
                return false
            }
            session.addInput(input)
            activeInput = input
        } catch {
            onCameraState?(false, "カメラ初期化失敗: \(error.localizedDescription)")
            return false
        }

        if !session.outputs.contains(videoOutput) {
            videoOutput.videoSettings = [
                kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
            ]
            videoOutput.alwaysDiscardsLateVideoFrames = true
            videoOutput.setSampleBufferDelegate(self, queue: captureQueue)
            guard session.canAddOutput(videoOutput) else {
                onCameraState?(false, "ビデオ出力を追加できませんでした。")
                return false
            }
            session.addOutput(videoOutput)
        }

        // Configure upright portrait buffer WITHOUT mirroring so Vision hand chirality stays anatomically accurate.
        if let connection = videoOutput.connection(with: .video) {
            if #available(iOS 17.0, *) {
                if connection.isVideoRotationAngleSupported(90) {
                    connection.videoRotationAngle = 90
                }
            } else {
                if connection.isVideoOrientationSupported {
                    connection.videoOrientation = .portrait
                }
            }
            if connection.isVideoMirroringSupported {
                connection.isVideoMirrored = false
            }
            if connection.isVideoStabilizationSupported {
                connection.preferredVideoStabilizationMode = .off
            }
        }

        // Select the lightest-weight 60fps format (>= 480px width) to minimize memory bandwidth and heat.
        let resolutionLabel = configureOptimal60HzFormat(for: device)
        captureQueue.async { [weak self] in
            self?.activeResolutionLabel = resolutionLabel
        }

        return true
    }

    private func configureOptimal60HzFormat(for device: AVCaptureDevice) -> String {
        let targetFPS: Double = 60.0
        var bestFormat: AVCaptureDevice.Format?
        var bestPixels: Int32 = Int32.max
        var bestMaxFPS: Double = 0

        // Pass 1: Look for the smallest resolution >= 480x360 that supports 60fps in native YUV 420.
        for format in device.formats {
            let subtype = CMFormatDescriptionGetMediaSubType(format.formatDescription)
            guard subtype == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ||
                  subtype == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange else {
                continue
            }
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            guard dims.width >= 480 && dims.height >= 360 else { continue }

            let maxRate = format.videoSupportedFrameRateRanges.map(\.maxFrameRate).max() ?? 0
            guard maxRate >= targetFPS - 0.5 else { continue }

            let pixels = dims.width * dims.height
            if pixels < bestPixels {
                bestPixels = pixels
                bestFormat = format
                bestMaxFPS = maxRate
            }
        }

        // Fallback: If front camera on an older device caps at 30fps, pick smallest >= 480x360 at highest FPS.
        if bestFormat == nil {
            for format in device.formats {
                let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
                guard dims.width >= 480 && dims.height >= 360 else { continue }
                let maxRate = format.videoSupportedFrameRateRanges.map(\.maxFrameRate).max() ?? 0
                let pixels = dims.width * dims.height
                if maxRate > bestMaxFPS || (abs(maxRate - bestMaxFPS) < 0.5 && pixels < bestPixels) {
                    bestFormat = format
                    bestMaxFPS = maxRate
                    bestPixels = pixels
                }
            }
        }

        guard let selected = bestFormat else {
            return "default"
        }

        let dims = CMVideoFormatDescriptionGetDimensions(selected.formatDescription)
        let clampedFPS = min(targetFPS, bestMaxFPS)
        let frameDuration = CMTime(value: 1, timescale: CMTimeScale(clampedFPS.rounded()))

        do {
            try device.lockForConfiguration()
            device.activeFormat = selected
            device.activeVideoMinFrameDuration = frameDuration
            device.activeVideoMaxFrameDuration = frameDuration
            if device.isLowLightBoostSupported {
                device.automaticallyEnablesLowLightBoostWhenAvailable = false
            }
            if selected.isVideoHDRSupported {
                device.automaticallyAdjustsVideoHDREnabled = false
                device.isVideoHDREnabled = false
            }
            if device.isSmoothAutoFocusSupported {
                device.isSmoothAutoFocusEnabled = false
            }
            device.unlockForConfiguration()
            return "\(dims.width)x\(dims.height)@\(Int(clampedFPS.rounded()))Hz"
        } catch {
            return "\(dims.width)x\(dims.height)"
        }
    }

    // MARK: - 60Hz Sample Buffer Delegate

    func captureOutput(
        _ output: AVCaptureOutput,
        didOutput sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        guard let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }

        let nowWall = Date().timeIntervalSince1970
        let nowMono = CFAbsoluteTimeGetCurrent()
        frameCounter &+= 1

        // Update capture FPS moving window
        fpsWindowCount += 1
        let fpsElapsed = nowMono - fpsWindowStart
        if fpsElapsed >= 0.5 {
            measuredCaptureFPS = Double(fpsWindowCount) / fpsElapsed
            fpsWindowCount = 0
            fpsWindowStart = nowMono
        }

        let config = configLock.withLock { $0 }
        let thermalState = ProcessInfo.processInfo.thermalState
        let effectivePreset = resolveEffectivePreset(requested: config.preset, thermal: thermalState, autoThrottle: config.autoThermalThrottle)

        // Decide which Vision requests run on this frame to optimize Neural Engine load
        let useGreenLED = (config.handMode == .greenLED)
        let runVisionHand: Bool
        let runFace: Bool
        switch effectivePreset {
        case .full60Hz:
            runVisionHand = !useGreenLED
            runFace = true
        case .balanced:
            // Interleaved: Hand on even frames (30Hz), Face on odd frames (30Hz)
            // In greenLED mode, LED runs every frame at 60Hz (<0.2ms) while face runs at 30Hz.
            runVisionHand = !useGreenLED && (frameCounter % 2 == 0)
            runFace = (frameCounter % 2 == 1)
        case .ultraLight:
            runVisionHand = !useGreenLED && (frameCounter % 3 == 0)
            runFace = (frameCounter % 4 == 1)
        }

        let mirrorX = config.useFrontCamera && config.mirrorFrontCamera
        let requestsToRun: [VNRequest]?
        if runFace && runVisionHand {
            requestsToRun = bothRequests
        } else if runFace {
            requestsToRun = faceOnlyRequests
        } else if runVisionHand {
            requestsToRun = handOnlyRequests
        } else {
            requestsToRun = nil
        }

        let t0 = CFAbsoluteTimeGetCurrent()
        var didWork = false

        if useGreenLED {
            processGreenLED(pixelBuffer: pixelBuffer, timestamp: nowMono, mirrorX: mirrorX, config: config)
            didWork = true
        }

        if let requests = requestsToRun {
            didWork = true
            let handler = VNImageRequestHandler(
                cvPixelBuffer: pixelBuffer,
                orientation: .up,
                options: emptyVisionOptions
            )
            do {
                try handler.perform(requests)
            } catch {
                // Skip failed frame cleanly without stalling stream
            }

            if runFace {
                processFaceResults(timestamp: nowMono, mirrorX: mirrorX, config: config)
            }
            if runVisionHand {
                processHandResults(timestamp: nowMono, mirrorX: mirrorX, config: config)
            }
        }

        if didWork {
            let elapsedMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000.0
            smoothedInferenceMs = smoothedInferenceMs == 0
                ? elapsedMs
                : (smoothedInferenceMs * 0.85 + elapsedMs * 0.15)
        }

        // Emit UDP packet only when tracking produced fresh data (default), or at fixed 60Hz if enabled
        if config.emitEveryCameraFrame || didWork {
            packetSeq &+= 1
            let packet = MotionPacket(
                v: 1,
                seq: packetSeq,
                ts: round4(nowWall),
                fps: round1(measuredCaptureFPS),
                face: quantizeFace(latestFilteredFace),
                hands: latestHands.map(quantizeHand)
            )
            onPacket?(packet)
        }

        // Publish UI telemetry at ~20Hz so SwiftUI redraws never eat into 60Hz budget
        if nowMono - lastTelemetryPublish >= 0.05 {
            lastTelemetryPublish = nowMono
            let snapshot = TrackingTelemetry(
                captureFPS: measuredCaptureFPS,
                inferenceMs: smoothedInferenceMs,
                activeResolution: activeResolutionLabel,
                effectivePreset: effectivePreset,
                thermalWarning: thermalState == .serious || thermalState == .critical,
                thermalLabel: thermalStateLabel(thermalState),
                face: latestFilteredFace,
                hands: latestHands
            )
            onTelemetry?(snapshot)
        }
    }

    // MARK: - Vision Post-Processing

    private func processFaceResults(timestamp: Double, mirrorX: Bool, config: TrackerConfig) {
        guard let observations = faceRequest.results, !observations.isEmpty else {
            latestRawFace = .empty
            latestFilteredFace = .empty
            return
        }

        // Track the primary (largest area) face so background people don't hijack control
        let primary = observations.max { a, b in
            (a.boundingBox.width * a.boundingBox.height) < (b.boundingBox.width * b.boundingBox.height)
        }!

        let rawYawDeg = (primary.yaw?.doubleValue ?? 0.0) * 180.0 / .pi
        let rawPitchDeg = (primary.pitch?.doubleValue ?? 0.0) * 180.0 / .pi
        let rawRollDeg = (primary.roll?.doubleValue ?? 0.0) * 180.0 / .pi

        // Base orientation in mirrored selfie view (+yaw = right, +pitch = up, +roll = clockwise)
        var signedYaw = mirrorX ? -rawYawDeg : rawYawDeg
        var signedPitch = -rawPitchDeg
        var signedRoll = mirrorX ? -rawRollDeg : rawRollDeg

        if config.invertFaceYaw { signedYaw = -signedYaw }
        if config.invertFacePitch { signedPitch = -signedPitch }
        if config.invertFaceRoll { signedRoll = -signedRoll }

        if pendingCalibration {
            neutralYaw = signedYaw
            neutralPitch = signedPitch
            neutralRoll = signedRoll
            pendingCalibration = false
            faceFilter.reset()
        }

        let centerX = Double(primary.boundingBox.midX)
        let centerY = Double(primary.boundingBox.midY)
        var normX = mirrorX ? (1.0 - centerX) : centerX
        var normY = 1.0 - centerY // Convert Vision bottom-left to screen top-left
        if config.invertFaceX { normX = 1.0 - normX }
        if config.invertFaceY { normY = 1.0 - normY }

        let raw = FacePayload(
            detected: true,
            yaw: signedYaw - neutralYaw,
            pitch: signedPitch - neutralPitch,
            roll: signedRoll - neutralRoll,
            x: clamp01(normX),
            y: clamp01(normY),
            size: clamp01(Double(primary.boundingBox.height)),
            conf: clamp01(Double(primary.confidence))
        )

        latestRawFace = raw
        latestFilteredFace = config.enableSmoothing ? faceFilter.filter(raw, timestamp: timestamp) : raw
    }

    /// Ultra-fast two-pass green LED detector running directly on native NV12 YCbCr planes (<0.2ms/frame).
    /// Avoids RGB conversion and Vision AI overhead entirely while rejecting distant green reflections.
    private func processGreenLED(
        pixelBuffer: CVPixelBuffer,
        timestamp: Double,
        mirrorX: Bool,
        config: TrackerConfig
    ) {
        guard CVPixelBufferGetPlaneCount(pixelBuffer) >= 2 else {
            latestHands = []
            return
        }
        guard CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly) == kCVReturnSuccess else {
            return
        }
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }

        guard let yBase = CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0),
              let uvBase = CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 1) else {
            latestHands = []
            return
        }

        let yWidth = CVPixelBufferGetWidthOfPlane(pixelBuffer, 0)
        let yHeight = CVPixelBufferGetHeightOfPlane(pixelBuffer, 0)
        let yStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0)

        let uvWidth = CVPixelBufferGetWidthOfPlane(pixelBuffer, 1)
        let uvHeight = CVPixelBufferGetHeightOfPlane(pixelBuffer, 1)
        let uvStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 1)

        guard uvWidth > 0, uvHeight > 0, yWidth > 0, yHeight > 0 else {
            latestHands = []
            return
        }

        let yPtr = yBase.assumingMemoryBound(to: UInt8.self)
        let uvPtr = uvBase.assumingMemoryBound(to: UInt8.self)

        let minLuma = Int(max(0, min(255, config.ledMinBrightness)))
        let minGreen = Int(max(8, min(200, config.ledGreenThreshold)))

        // Pass 1: Coarse scan (step 2 on half-res chroma plane) to find strongest green LED peak
        var best1Score = 0
        var best1UX = -1
        var best1UY = -1
        let step = 2

        var uy = 0
        while uy < uvHeight {
            let yRow = yPtr.advanced(by: min(yHeight - 1, uy * 2) * yStride)
            let uvRow = uvPtr.advanced(by: uy * uvStride)
            var ux = 0
            while ux < uvWidth {
                let cb = Int(uvRow[ux * 2])
                let cr = Int(uvRow[ux * 2 + 1])
                if cb < 128 && cr < 128 {
                    let greenScore = (128 - cb) + (128 - cr)
                    if greenScore >= minGreen {
                        let yVal = Int(yRow[min(yWidth - 1, ux * 2)])
                        if yVal >= minLuma {
                            let score = greenScore * (yVal + 32)
                            if score > best1Score {
                                best1Score = score
                                best1UX = ux
                                best1UY = uy
                            }
                        }
                    }
                }
                ux += step
            }
            uy += step
        }

        guard best1UX >= 0 && best1UY >= 0 else {
            latestHands = []
            handFilters.removeAll()
            return
        }

        // Find optional second green LED peak outside an exclusion radius around Peak 1
        let exclusionRadius = max(14, min(uvWidth, uvHeight) / 8)
        let exclusionSq = exclusionRadius * exclusionRadius
        let minSecondScore = max(1, best1Score / 4)

        var best2Score = 0
        var best2UX = -1
        var best2UY = -1

        uy = 0
        while uy < uvHeight {
            let dy = uy - best1UY
            let dySq = dy * dy
            let yRow = yPtr.advanced(by: min(yHeight - 1, uy * 2) * yStride)
            let uvRow = uvPtr.advanced(by: uy * uvStride)
            var ux = 0
            while ux < uvWidth {
                let dx = ux - best1UX
                if dx * dx + dySq >= exclusionSq {
                    let cb = Int(uvRow[ux * 2])
                    let cr = Int(uvRow[ux * 2 + 1])
                    if cb < 128 && cr < 128 {
                        let greenScore = (128 - cb) + (128 - cr)
                        if greenScore >= minGreen {
                            let yVal = Int(yRow[min(yWidth - 1, ux * 2)])
                            if yVal >= minLuma {
                                let score = greenScore * (yVal + 32)
                                if score >= minSecondScore && score > best2Score {
                                    best2Score = score
                                    best2UX = ux
                                    best2UY = uy
                                }
                            }
                        }
                    }
                }
                ux += step
            }
            uy += step
        }

        let radius = max(10, min(uvWidth, uvHeight) / 7)

        func refineCentroid(peakX: Int, peakY: Int, otherX: Int?, otherY: Int?) -> (normX: Double, normY: Double, size: Double, conf: Double)? {
            let minX = max(0, peakX - radius)
            let maxX = min(uvWidth - 1, peakX + radius)
            let minY = max(0, peakY - radius)
            let maxY = min(uvHeight - 1, peakY + radius)

            var sumX = 0.0
            var sumY = 0.0
            var sumW = 0.0
            var matchCount = 0

            for cy in minY...maxY {
                let yRow = yPtr.advanced(by: min(yHeight - 1, cy * 2) * yStride)
                let uvRow = uvPtr.advanced(by: cy * uvStride)
                for cx in minX...maxX {
                    if let ox = otherX, let oy = otherY {
                        let dSelf = (cx - peakX) * (cx - peakX) + (cy - peakY) * (cy - peakY)
                        let dOther = (cx - ox) * (cx - ox) + (cy - oy) * (cy - oy)
                        if dOther < dSelf { continue }
                    }
                    let cb = Int(uvRow[cx * 2])
                    let cr = Int(uvRow[cx * 2 + 1])
                    if cb < 128 && cr < 128 {
                        let greenScore = (128 - cb) + (128 - cr)
                        if greenScore >= minGreen {
                            let yVal = Int(yRow[min(yWidth - 1, cx * 2)])
                            if yVal >= minLuma {
                                let w = Double(greenScore * (yVal - minLuma + 16))
                                sumX += Double(cx) * w
                                sumY += Double(cy) * w
                                sumW += w
                                matchCount += 1
                            }
                        }
                    }
                }
            }

            guard matchCount >= 2, sumW > 0 else {
                return nil
            }

            var normX = (sumX / sumW) / Double(uvWidth)
            var normY = (sumY / sumW) / Double(uvHeight)
            if mirrorX { normX = 1.0 - normX }
            if config.swapHandXY { swap(&normX, &normY) }
            if config.invertHandX { normX = 1.0 - normX }
            if config.invertHandY { normY = 1.0 - normY }

            let areaFraction = Double(matchCount) / Double(uvWidth * uvHeight)
            let blobSize = clamp01((areaFraction.squareRoot()) * 4.5)
            let conf = clamp01(Double(matchCount) / 25.0)
            return (clamp01(normX), clamp01(normY), blobSize, conf)
        }

        let hasPeak2 = (best2UX >= 0 && best2UY >= 0)
        var detected: [(normX: Double, normY: Double, size: Double, conf: Double)] = []
        detected.reserveCapacity(2)

        if let p1 = refineCentroid(
            peakX: best1UX,
            peakY: best1UY,
            otherX: hasPeak2 ? best2UX : nil,
            otherY: hasPeak2 ? best2UY : nil
        ) {
            detected.append(p1)
        }
        if hasPeak2, let p2 = refineCentroid(
            peakX: best2UX,
            peakY: best2UY,
            otherX: best1UX,
            otherY: best1UY
        ) {
            detected.append(p2)
        }

        guard !detected.isEmpty else {
            latestHands = []
            handFilters.removeAll()
            return
        }

        detected.sort { $0.normX < $1.normX }

        // Prevent left/right label flipping (and filter jumps) when two LEDs align vertically (similar X).
        if detected.count == 2,
           abs(detected[1].normX - detected[0].normX) < 0.06,
           let prevLeft = latestHands.first(where: { $0.side == "led_left" }),
           let prevRight = latestHands.first(where: { $0.side == "led_right" }) {
            let keepCost =
                hypot(detected[0].normX - prevLeft.x, detected[0].normY - prevLeft.y) +
                hypot(detected[1].normX - prevRight.x, detected[1].normY - prevRight.y)
            let swapCost =
                hypot(detected[0].normX - prevRight.x, detected[0].normY - prevRight.y) +
                hypot(detected[1].normX - prevLeft.x, detected[1].normY - prevLeft.y)
            if swapCost < keepCost {
                detected.swapAt(0, 1)
            }
        }

        var results: [HandPayload] = []
        results.reserveCapacity(detected.count)
        var seenSides = Set<String>()

        for (idx, pt) in detected.enumerated() {
            let sideLabel: String
            if detected.count == 1 {
                sideLabel = "led_green"
            } else {
                sideLabel = (idx == 0) ? "led_left" : "led_right"
            }
            seenSides.insert(sideLabel)

            let rawHand = HandPayload(
                side: sideLabel,
                x: pt.normX,
                y: pt.normY,
                wristX: pt.normX,
                wristY: pt.normY,
                size: pt.size,
                pinch: 0.0,
                openness: 0.0,
                conf: pt.conf
            )

            if config.enableSmoothing {
                var bank = handFilters[sideLabel] ?? HandFilterBank()
                let filtered = bank.filter(rawHand, timestamp: timestamp)
                handFilters[sideLabel] = bank
                results.append(filtered)
            } else {
                results.append(rawHand)
            }
        }

        if handFilters.count > seenSides.count {
            handFilters = handFilters.filter { seenSides.contains($0.key) }
        }
        latestHands = results
    }

    private func processHandResults(timestamp: Double, mirrorX: Bool, config: TrackerConfig) {
        guard let observations = handRequest.results, !observations.isEmpty else {
            latestHands = []
            return
        }

        var parsed: [HandPayload] = []
        parsed.reserveCapacity(observations.count)
        var seenSides = Set<String>()

        for (index, obs) in observations.enumerated() {
            // Position-only fast path: skip chirality, pinch, and fingertip openness queries.
            let wrist = try? obs.recognizedPoint(.wrist)
            let middleMCP = try? obs.recognizedPoint(.middleMCP)

            let validWrist = (wrist != nil && wrist!.confidence >= 0.15) ? wrist : nil
            let validPalm = (middleMCP != nil && middleMCP!.confidence >= 0.15) ? middleMCP : nil

            guard let primaryPoint = validPalm ?? validWrist else {
                continue
            }
            let baseWrist = validWrist ?? primaryPoint

            // Base screen-space coordinates: (0,0) = top-left, (1,1) = bottom-right
            var palmX = mirrorX ? (1.0 - Double(primaryPoint.location.x)) : Double(primaryPoint.location.x)
            var palmY = 1.0 - Double(primaryPoint.location.y)
            var wristX = mirrorX ? (1.0 - Double(baseWrist.location.x)) : Double(baseWrist.location.x)
            var wristY = 1.0 - Double(baseWrist.location.y)

            if config.swapHandXY {
                swap(&palmX, &palmY)
                swap(&wristX, &wristY)
            }
            if config.invertHandX {
                palmX = 1.0 - palmX
                wristX = 1.0 - wristX
            }
            if config.invertHandY {
                palmY = 1.0 - palmY
                wristY = 1.0 - wristY
            }

            let handScale = max(0.03, distance(baseWrist.location, primaryPoint.location))
            let sideLabel = "hand_\(index)"
            seenSides.insert(sideLabel)

            let rawHand = HandPayload(
                side: sideLabel,
                x: clamp01(palmX),
                y: clamp01(palmY),
                wristX: clamp01(wristX),
                wristY: clamp01(wristY),
                size: clamp01(handScale),
                pinch: 0.0,
                openness: 0.0,
                conf: clamp01(Double(primaryPoint.confidence))
            )

            if config.enableSmoothing {
                var bank = handFilters[sideLabel] ?? HandFilterBank()
                let filtered = bank.filter(rawHand, timestamp: timestamp)
                handFilters[sideLabel] = bank
                parsed.append(filtered)
            } else {
                parsed.append(rawHand)
            }
        }

        // Evict stale filter banks for hands no longer present
        if handFilters.count > seenSides.count {
            handFilters = handFilters.filter { seenSides.contains($0.key) }
        }

        parsed.sort { $0.x < $1.x }
        latestHands = parsed
    }

    // MARK: - Helpers

    private func resolveEffectivePreset(
        requested: PerformancePreset,
        thermal: ProcessInfo.ThermalState,
        autoThrottle: Bool
    ) -> PerformancePreset {
        guard autoThrottle else { return requested }
        switch thermal {
        case .critical:
            return .ultraLight
        case .serious:
            return requested == .full60Hz ? .balanced : .ultraLight
        default:
            return requested
        }
    }

    private func thermalStateLabel(_ state: ProcessInfo.ThermalState) -> String {
        switch state {
        case .nominal:  return "正常"
        case .fair:     return "やや発熱"
        case .serious:  return "高温(自動抑制)"
        case .critical: return "危険(自動抑制)"
        @unknown default: return "不明"
        }
    }

    private func distance(_ a: CGPoint, _ b: CGPoint) -> Double {
        let dx = Double(a.x - b.x)
        let dy = Double(a.y - b.y)
        return (dx * dx + dy * dy).squareRoot()
    }

    private func clamp01(_ value: Double) -> Double {
        min(1.0, max(0.0, value))
    }

    private func round1(_ value: Double) -> Double {
        (value * 10.0).rounded() / 10.0
    }

    private func round3(_ value: Double) -> Double {
        (value * 1000.0).rounded() / 1000.0
    }

    private func round4(_ value: Double) -> Double {
        (value * 10000.0).rounded() / 10000.0
    }

    private func quantizeFace(_ f: FacePayload) -> FacePayload {
        FacePayload(
            detected: f.detected,
            yaw: round1(f.yaw),
            pitch: round1(f.pitch),
            roll: round1(f.roll),
            x: round3(f.x),
            y: round3(f.y),
            size: round3(f.size),
            conf: round3(f.conf)
        )
    }

    private func quantizeHand(_ h: HandPayload) -> HandPayload {
        HandPayload(
            side: h.side,
            x: round3(h.x),
            y: round3(h.y),
            wristX: round3(h.wristX),
            wristY: round3(h.wristY),
            size: round3(h.size),
            pinch: round3(h.pinch),
            openness: round3(h.openness),
            conf: round3(h.conf)
        )
    }
}
