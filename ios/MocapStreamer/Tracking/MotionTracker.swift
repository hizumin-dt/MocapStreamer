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
    @Published var config = TrackerConfig() {
        didSet {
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
        let session = AVCaptureSession()
        self.captureSession = session
        self.pipeline = CapturePipeline(session: session, initialConfig: TrackerConfig())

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
        let runHand: Bool
        let runFace: Bool
        switch effectivePreset {
        case .full60Hz:
            runHand = true
            runFace = true
        case .balanced:
            // Interleaved: Hand on even frames (30Hz), Face on odd frames (30Hz)
            // -> Only 1 Vision model runs per 16.6ms frame!
            runHand = (frameCounter % 2 == 0)
            runFace = (frameCounter % 2 == 1)
        case .ultraLight:
            // Decimated: Hand at 20Hz, Face at 15Hz
            runHand = (frameCounter % 3 == 0)
            runFace = (frameCounter % 4 == 1)
        }

        let mirrorX = config.useFrontCamera && config.mirrorFrontCamera
        let requestsToRun: [VNRequest]?
        if runFace && runHand {
            requestsToRun = bothRequests
        } else if runFace {
            requestsToRun = faceOnlyRequests
        } else if runHand {
            requestsToRun = handOnlyRequests
        } else {
            requestsToRun = nil
        }

        if let requests = requestsToRun {
            let t0 = CFAbsoluteTimeGetCurrent()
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
            let elapsedMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000.0
            smoothedInferenceMs = smoothedInferenceMs == 0
                ? elapsedMs
                : (smoothedInferenceMs * 0.85 + elapsedMs * 0.15)

            if runFace {
                processFaceResults(timestamp: nowMono, mirrorX: mirrorX, enableSmoothing: config.enableSmoothing)
            }
            if runHand {
                processHandResults(timestamp: nowMono, mirrorX: mirrorX, enableSmoothing: config.enableSmoothing)
            }
        }

        // Emit UDP packet only when Vision produced fresh data (default), or at fixed 60Hz if enabled
        if config.emitEveryCameraFrame || requestsToRun != nil {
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

    private func processFaceResults(timestamp: Double, mirrorX: Bool, enableSmoothing: Bool) {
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

        // Make +yaw turn right and +roll tilt clockwise in the user's mirrored selfie view
        let signedYaw = mirrorX ? -rawYawDeg : rawYawDeg
        let signedPitch = -rawPitchDeg // Invert Vision pitch so +pitch = looking up
        let signedRoll = mirrorX ? -rawRollDeg : rawRollDeg

        if pendingCalibration {
            neutralYaw = signedYaw
            neutralPitch = signedPitch
            neutralRoll = signedRoll
            pendingCalibration = false
            faceFilter.reset()
        }

        let centerX = Double(primary.boundingBox.midX)
        let centerY = Double(primary.boundingBox.midY)
        let normX = mirrorX ? (1.0 - centerX) : centerX
        let normY = 1.0 - centerY // Convert Vision bottom-left to screen top-left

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
        latestFilteredFace = enableSmoothing ? faceFilter.filter(raw, timestamp: timestamp) : raw
    }

    private func processHandResults(timestamp: Double, mirrorX: Bool, enableSmoothing: Bool) {
        guard let observations = handRequest.results, !observations.isEmpty else {
            latestHands = []
            return
        }

        var parsed: [HandPayload] = []
        parsed.reserveCapacity(observations.count)
        var seenSides = Set<String>()

        for (index, obs) in observations.enumerated() {
            guard let wrist = try? obs.recognizedPoint(.wrist), wrist.confidence >= 0.25 else {
                continue
            }

            let middleMCP = try? obs.recognizedPoint(.middleMCP)
            let palmPoint = (middleMCP != nil && middleMCP!.confidence >= 0.25) ? middleMCP! : wrist

            let palmX = mirrorX ? (1.0 - Double(palmPoint.location.x)) : Double(palmPoint.location.x)
            let palmY = 1.0 - Double(palmPoint.location.y)
            let wristX = mirrorX ? (1.0 - Double(wrist.location.x)) : Double(wrist.location.x)
            let wristY = 1.0 - Double(wrist.location.y)

            let handScale = max(0.03, distance(wrist.location, palmPoint.location))

            // Pinch metric: 1.0 when thumbTip and indexTip touch, 0.0 when open
            var pinchValue = 0.0
            if let thumbTip = try? obs.recognizedPoint(.thumbTip),
               let indexTip = try? obs.recognizedPoint(.indexTip),
               thumbTip.confidence >= 0.25, indexTip.confidence >= 0.25 {
                let pinchRatio = distance(thumbTip.location, indexTip.location) / handScale
                pinchValue = clamp01(1.0 - (pinchRatio - 0.22) / 0.90)
            }

            // Openness metric: 1.0 = open palm, 0.0 = closed fist
            var tipSum = 0.0
            var tipCount = 0
            let tipJoints: [VNHumanHandPoseObservation.JointName] = [.indexTip, .middleTip, .ringTip, .littleTip]
            for joint in tipJoints {
                if let pt = try? obs.recognizedPoint(joint), pt.confidence >= 0.25 {
                    tipSum += distance(pt.location, wrist.location) / handScale
                    tipCount += 1
                }
            }
            let opennessValue: Double
            if tipCount > 0 {
                let avgRatio = tipSum / Double(tipCount)
                opennessValue = clamp01((avgRatio - 1.05) / 1.10)
            } else {
                opennessValue = 0.5
            }

            var sideLabel: String
            switch obs.chirality {
            case .left:    sideLabel = "left"
            case .right:   sideLabel = "right"
            default:       sideLabel = "unknown_\(index)"
            }
            if seenSides.contains(sideLabel) {
                sideLabel = "\(sideLabel)_\(index)"
            }
            seenSides.insert(sideLabel)

            let rawHand = HandPayload(
                side: sideLabel,
                x: clamp01(palmX),
                y: clamp01(palmY),
                wristX: clamp01(wristX),
                wristY: clamp01(wristY),
                size: clamp01(handScale),
                pinch: pinchValue,
                openness: opennessValue,
                conf: clamp01(Double(min(wrist.confidence, palmPoint.confidence)))
            )

            if enableSmoothing {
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

        parsed.sort { $0.side < $1.side }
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
