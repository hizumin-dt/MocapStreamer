import SwiftUI
import UIKit

// Monochrome Liquid Glass palette matching pc_receiver/web_ui/index.html
private enum GlassPalette {
    static let bgTop = Color(red: 0.980, green: 0.984, blue: 0.988)      // #fafbfc
    static let bgMid = Color(red: 0.945, green: 0.949, blue: 0.961)      // #f1f2f5
    static let bgBot = Color(red: 0.965, green: 0.969, blue: 0.976)      // #f6f7f9
    static let ink = Color(red: 0.067, green: 0.067, blue: 0.078)        // #111114
    static let inkSecondary = Color(red: 0.290, green: 0.290, blue: 0.322) // #4a4a52
    static let inkMuted = Color(red: 0.494, green: 0.494, blue: 0.533)   // #7e7e88
    static let edge = Color.black.opacity(0.08)
    static let stopRedTop = Color(red: 0.937, green: 0.267, blue: 0.267) // #ef4444
    static let stopRedBot = Color(red: 0.863, green: 0.149, blue: 0.149) // #dc2626
}

private struct LiquidGlassCardModifier: ViewModifier {
    var cornerRadius: CGFloat = 18

    func body(content: Content) -> some View {
        content
            .background(
                RoundedRectangle(cornerRadius: cornerRadius, style: .continuous)
                    .fill(.ultraThinMaterial)
                    .overlay(
                        RoundedRectangle(cornerRadius: cornerRadius, style: .continuous)
                            .fill(Color.white.opacity(0.56))
                    )
            )
            .overlay(
                RoundedRectangle(cornerRadius: cornerRadius, style: .continuous)
                    .strokeBorder(Color.white.opacity(0.92), lineWidth: 1)
            )
            .overlay(
                RoundedRectangle(cornerRadius: cornerRadius, style: .continuous)
                    .strokeBorder(GlassPalette.edge, lineWidth: 0.6)
            )
            .shadow(color: Color.black.opacity(0.055), radius: 14, x: 0, y: 6)
            .shadow(color: Color.black.opacity(0.025), radius: 3, x: 0, y: 1)
    }
}

private extension View {
    func liquidGlassCard(cornerRadius: CGFloat = 18) -> some View {
        modifier(LiquidGlassCardModifier(cornerRadius: cornerRadius))
    }
}

struct ContentView: View {
    @StateObject private var tracker = MotionTracker()

    @AppStorage("pcHost") private var pcHost: String = "192.168.1.10"
    @AppStorage("pcPort") private var pcPortText: String = "9000"

    @State private var showPreview: Bool = true
    @State private var showSettings: Bool = false
    @FocusState private var focusedField: Field?

    private enum Field {
        case host, port
    }

    var body: some View {
        ZStack {
            ambientBackground

            VStack(spacing: 12) {
                telemetryHeader
                cameraStage
                liveDataStrip
                connectionControlPanel
            }
            .padding(.horizontal, 14)
            .padding(.vertical, 10)
        }
        .preferredColorScheme(.light)
        .onAppear {
            tracker.startCamera()
        }
        .onDisappear {
            tracker.stopStreaming()
            tracker.stopCamera()
            UIApplication.shared.isIdleTimerDisabled = false
        }
        .onChange(of: tracker.networkStats.isStreaming) { streaming in
            UIApplication.shared.isIdleTimerDisabled = streaming
        }
        .sheet(isPresented: $showSettings) {
            SettingsSheet(config: $tracker.config)
                .presentationDetents([.medium, .large])
                .preferredColorScheme(.light)
        }
    }

    // MARK: - Ambient Monochrome Background

    private var ambientBackground: some View {
        ZStack {
            LinearGradient(
                colors: [GlassPalette.bgTop, GlassPalette.bgMid, GlassPalette.bgBot],
                startPoint: .top,
                endPoint: .bottom
            )

            Circle()
                .fill(
                    RadialGradient(
                        colors: [Color.white.opacity(0.95), Color(white: 0.89).opacity(0.45), .clear],
                        center: .center,
                        startRadius: 10,
                        endRadius: 210
                    )
                )
                .frame(width: 420, height: 420)
                .offset(x: -120, y: -280)

            Circle()
                .fill(
                    RadialGradient(
                        colors: [Color(white: 0.84).opacity(0.45), .clear],
                        center: .center,
                        startRadius: 10,
                        endRadius: 200
                    )
                )
                .frame(width: 380, height: 380)
                .offset(x: 150, y: -60)

            Circle()
                .fill(
                    RadialGradient(
                        colors: [Color.white.opacity(0.90), Color(white: 0.87).opacity(0.35), .clear],
                        center: .center,
                        startRadius: 10,
                        endRadius: 220
                    )
                )
                .frame(width: 440, height: 440)
                .offset(x: 40, y: 310)
        }
        .ignoresSafeArea()
    }

    // MARK: - Top Telemetry HUD

    private var telemetryHeader: some View {
        HStack(spacing: 7) {
            metricPill(
                title: "CAM",
                value: String(format: "%.0fHz", tracker.telemetry.captureFPS),
                active: tracker.telemetry.captureFPS >= 55
            )
            metricPill(
                title: "UDP",
                value: tracker.networkStats.isStreaming
                    ? String(format: "%.0fHz", tracker.networkStats.sentFPS)
                    : "OFF",
                active: tracker.networkStats.isStreaming
            )
            metricPill(
                title: "推論",
                value: String(format: "%.1fms", tracker.telemetry.inferenceMs),
                active: tracker.telemetry.inferenceMs > 0 && tracker.telemetry.inferenceMs < 12
            )
            metricPill(
                title: "温度",
                value: tracker.telemetry.thermalLabel,
                active: !tracker.telemetry.thermalWarning,
                warn: tracker.telemetry.thermalWarning
            )

            Spacer(minLength: 4)

            Button {
                showSettings = true
            } label: {
                Image(systemName: "slider.horizontal.3")
                    .font(.system(size: 15, weight: .semibold))
                    .foregroundStyle(GlassPalette.ink)
                    .frame(width: 36, height: 36)
                    .liquidGlassCard(cornerRadius: 18)
            }
            .accessibilityLabel("最適化設定")
        }
    }

    private func metricPill(title: String, value: String, active: Bool, warn: Bool = false) -> some View {
        VStack(alignment: .leading, spacing: 1) {
            HStack(spacing: 4) {
                Circle()
                    .fill(warn ? GlassPalette.stopRedBot : (active ? GlassPalette.ink : GlassPalette.inkMuted.opacity(0.45)))
                    .frame(width: 5, height: 5)
                Text(title)
                    .font(.system(size: 9, weight: .semibold, design: .monospaced))
                    .foregroundStyle(GlassPalette.inkMuted)
            }
            Text(value)
                .font(.system(size: 11.5, weight: .semibold, design: .monospaced))
                .foregroundStyle(warn ? GlassPalette.stopRedBot : GlassPalette.ink)
                .lineLimit(1)
        }
        .padding(.horizontal, 9)
        .padding(.vertical, 6)
        .liquidGlassCard(cornerRadius: 12)
    }

    // MARK: - Camera Preview & Power Save Stage

    private var cameraStage: some View {
        ZStack {
            if let err = tracker.permissionError {
                VStack(spacing: 10) {
                    Image(systemName: "camera.fill.badge.ellipsis")
                        .font(.system(size: 32))
                        .foregroundStyle(GlassPalette.inkSecondary)
                    Text(err)
                        .font(.callout)
                        .multilineTextAlignment(.center)
                        .foregroundStyle(GlassPalette.ink)
                }
                .padding(24)
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .liquidGlassCard(cornerRadius: 22)
            } else if showPreview {
                ZStack {
                    CameraPreviewView(
                        session: tracker.captureSession,
                        mirrorPreview: tracker.config.useFrontCamera && tracker.config.mirrorFrontCamera
                    )
                    TrackingOverlayView(
                        face: tracker.telemetry.face,
                        hands: tracker.telemetry.hands
                    )
                }
                .clipShape(RoundedRectangle(cornerRadius: 22, style: .continuous))
                .overlay(
                    RoundedRectangle(cornerRadius: 22, style: .continuous)
                        .strokeBorder(
                            tracker.networkStats.isStreaming
                                ? GlassPalette.ink.opacity(0.42)
                                : Color.white.opacity(0.92),
                            lineWidth: 1.5
                        )
                )
                .shadow(color: Color.black.opacity(0.08), radius: 18, x: 0, y: 8)
            } else {
                VStack(spacing: 12) {
                    ZStack {
                        Circle()
                            .fill(GlassPalette.ink.opacity(0.06))
                            .frame(width: 54, height: 54)
                        Circle()
                            .fill(GlassPalette.ink)
                            .frame(width: 14, height: 14)
                    }
                    Text("プレビューOFF（省電力モード）")
                        .font(.system(size: 16, weight: .semibold))
                        .foregroundStyle(GlassPalette.ink)
                    Text("カメラとUDP送信はバックグラウンドで継続中です")
                        .font(.caption)
                        .foregroundStyle(GlassPalette.inkMuted)
                    Text("\(tracker.telemetry.activeResolution) · \(tracker.telemetry.effectivePreset.displayName)")
                        .font(.system(size: 11, weight: .medium, design: .monospaced))
                        .foregroundStyle(GlassPalette.inkSecondary)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 5)
                        .background(GlassPalette.ink.opacity(0.05), in: Capsule())
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .liquidGlassCard(cornerRadius: 22)
            }

            // Floating quick actions on preview stage
            VStack {
                HStack(spacing: 8) {
                    Text("\(tracker.telemetry.activeResolution) · \(tracker.telemetry.effectivePreset.displayName)")
                        .font(.system(size: 10, weight: .semibold, design: .monospaced))
                        .foregroundStyle(GlassPalette.ink)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 5)
                        .background(.ultraThinMaterial, in: Capsule())
                        .overlay(Capsule().fill(Color.white.opacity(0.52)).allowsHitTesting(false))
                        .overlay(Capsule().strokeBorder(Color.white.opacity(0.88), lineWidth: 0.8))

                    Spacer()

                    Button {
                        showPreview.toggle()
                    } label: {
                        Label(showPreview ? "画面OFF" : "画面ON", systemImage: showPreview ? "eye.slash" : "eye")
                            .font(.system(size: 11, weight: .semibold))
                            .foregroundStyle(GlassPalette.ink)
                            .padding(.horizontal, 10)
                            .padding(.vertical, 6)
                            .background(.ultraThinMaterial, in: Capsule())
                            .overlay(Capsule().fill(Color.white.opacity(0.55)).allowsHitTesting(false))
                            .overlay(Capsule().strokeBorder(Color.white.opacity(0.9), lineWidth: 0.8))
                    }

                    Button {
                        tracker.config.useFrontCamera.toggle()
                    } label: {
                        Image(systemName: "arrow.triangle.2.circlepath.camera")
                            .font(.system(size: 12, weight: .semibold))
                            .foregroundStyle(GlassPalette.ink)
                            .padding(8)
                            .background(.ultraThinMaterial, in: Circle())
                            .overlay(Circle().fill(Color.white.opacity(0.55)).allowsHitTesting(false))
                            .overlay(Circle().strokeBorder(Color.white.opacity(0.9), lineWidth: 0.8))
                    }
                }
                .padding(11)

                Spacer()
            }
        }
        .frame(maxHeight: .infinity)
    }

    // MARK: - Live Tracking Readout

    private var liveDataStrip: some View {
        HStack(spacing: 10) {
            // Face orientation card
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text("FACE")
                        .font(.system(size: 10, weight: .bold, design: .monospaced))
                        .foregroundStyle(GlassPalette.inkSecondary)
                    Spacer()
                    statusPill(text: tracker.telemetry.face.detected ? "検出" : "待機", on: tracker.telemetry.face.detected)
                }
                Text(String(
                    format: "Y:%+5.1f° P:%+5.1f° R:%+5.1f°",
                    tracker.telemetry.face.yaw,
                    tracker.telemetry.face.pitch,
                    tracker.telemetry.face.roll
                ))
                .font(.system(size: 10.5, weight: .medium, design: .monospaced))
                .foregroundStyle(GlassPalette.ink)
                .lineLimit(1)
                .minimumScaleFactor(0.85)
            }
            .padding(11)
            .frame(maxWidth: .infinity, alignment: .leading)
            .liquidGlassCard(cornerRadius: 16)

            // Hands / LED card (includes dual-LED X/Y diff % for vertical alignment checks)
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text(tracker.config.handMode == .greenLED ? "LED" : "HANDS")
                        .font(.system(size: 10, weight: .bold, design: .monospaced))
                        .foregroundStyle(GlassPalette.inkSecondary)
                    Spacer()
                    statusPill(
                        text: tracker.config.handMode == .greenLED
                            ? (tracker.telemetry.hands.isEmpty ? "待機" : "\(tracker.telemetry.hands.count)点")
                            : "\(tracker.telemetry.hands.count)/\(tracker.config.maxHands)",
                        on: !tracker.telemetry.hands.isEmpty
                    )
                }
                ledReadoutText
                    .font(.system(size: 10.5, weight: .medium, design: .monospaced))
                    .foregroundStyle(tracker.telemetry.hands.isEmpty ? GlassPalette.inkMuted : GlassPalette.ink)
                    .lineLimit(1)
                    .minimumScaleFactor(0.85)
            }
            .padding(11)
            .frame(maxWidth: .infinity, alignment: .leading)
            .liquidGlassCard(cornerRadius: 16)
        }
    }

    @ViewBuilder
    private var ledReadoutText: some View {
        let ledHands = tracker.telemetry.hands.filter { $0.side.hasPrefix("led_") }
        if tracker.config.handMode == .greenLED && ledHands.count >= 2 {
            let dxPct = min(100, Int((abs(ledHands[1].x - ledHands[0].x) * 100.0).rounded()))
            let dyPct = min(100, Int((abs(ledHands[1].y - ledHands[0].y) * 100.0).rounded()))
            Text("X差:\(dxPct)% Y差:\(dyPct)%")
        } else if let primary = tracker.telemetry.hands.first {
            let xPct = min(100, Int((primary.x * 100.0).rounded()))
            let yPct = min(100, Int((primary.y * 100.0).rounded()))
            let zPct = min(100, Int((primary.size * 100.0).rounded()))
            Text("X:\(xPct)% Y:\(yPct)% Z:\(zPct)%")
        } else {
            Text(tracker.config.handMode == .greenLED ? "緑LEDを映してください" : "手を映してください")
        }
    }

    private func statusPill(text: String, on: Bool) -> some View {
        Text(text)
            .font(.system(size: 9.5, weight: .semibold))
            .foregroundStyle(on ? Color.white : GlassPalette.inkMuted)
            .padding(.horizontal, 6)
            .padding(.vertical, 2)
            .background(on ? GlassPalette.ink : GlassPalette.ink.opacity(0.06), in: Capsule())
    }

    // MARK: - UDP Connection & Calibration Controls

    private var connectionControlPanel: some View {
        VStack(spacing: 10) {
            HStack(spacing: 8) {
                VStack(alignment: .leading, spacing: 3) {
                    Text("PC IPアドレス")
                        .font(.system(size: 10.5, weight: .medium))
                        .foregroundStyle(GlassPalette.inkMuted)
                    TextField("192.168.1.10", text: $pcHost)
                        .keyboardType(.decimalPad)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .focused($focusedField, equals: .host)
                        .font(.system(size: 14, weight: .semibold, design: .monospaced))
                        .foregroundStyle(GlassPalette.ink)
                        .padding(.horizontal, 11)
                        .padding(.vertical, 9)
                        .background(Color.white.opacity(0.76), in: RoundedRectangle(cornerRadius: 11, style: .continuous))
                        .overlay(RoundedRectangle(cornerRadius: 11, style: .continuous).strokeBorder(GlassPalette.edge, lineWidth: 1))
                }

                VStack(alignment: .leading, spacing: 3) {
                    Text("ポート")
                        .font(.system(size: 10.5, weight: .medium))
                        .foregroundStyle(GlassPalette.inkMuted)
                    TextField("9000", text: $pcPortText)
                        .keyboardType(.numberPad)
                        .focused($focusedField, equals: .port)
                        .font(.system(size: 14, weight: .semibold, design: .monospaced))
                        .foregroundStyle(GlassPalette.ink)
                        .frame(width: 78)
                        .padding(.horizontal, 11)
                        .padding(.vertical, 9)
                        .background(Color.white.opacity(0.76), in: RoundedRectangle(cornerRadius: 11, style: .continuous))
                        .overlay(RoundedRectangle(cornerRadius: 11, style: .continuous).strokeBorder(GlassPalette.edge, lineWidth: 1))
                }
            }

            HStack(spacing: 8) {
                Button {
                    focusedField = nil
                    if tracker.networkStats.isStreaming {
                        tracker.stopStreaming()
                    } else {
                        let port = UInt16(pcPortText) ?? 9000
                        tracker.startStreaming(host: pcHost, port: port)
                    }
                } label: {
                    HStack(spacing: 6) {
                        Image(systemName: tracker.networkStats.isStreaming ? "stop.fill" : "paperplane.fill")
                            .font(.system(size: 13, weight: .semibold))
                        Text(tracker.networkStats.isStreaming ? "UDP送信を停止" : "PCへUDP送信開始")
                            .font(.system(size: 14, weight: .semibold))
                    }
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 13)
                    .foregroundStyle(Color.white)
                    .background(
                        LinearGradient(
                            colors: tracker.networkStats.isStreaming
                                ? [GlassPalette.stopRedTop, GlassPalette.stopRedBot]
                                : [Color(red: 0.141, green: 0.141, blue: 0.161), GlassPalette.ink],
                            startPoint: .top,
                            endPoint: .bottom
                        ),
                        in: Capsule()
                    )
                    .shadow(
                        color: tracker.networkStats.isStreaming
                            ? GlassPalette.stopRedBot.opacity(0.28)
                            : Color.black.opacity(0.20),
                        radius: 10,
                        x: 0,
                        y: 4
                    )
                }

                Button {
                    tracker.calibrateNeutralHeadPose()
                } label: {
                    VStack(spacing: 2) {
                        Image(systemName: "scope")
                            .font(.system(size: 13, weight: .semibold))
                        Text("正面基準")
                            .font(.system(size: 10, weight: .semibold))
                    }
                    .frame(width: 74)
                    .padding(.vertical, 9)
                    .foregroundStyle(tracker.isCalibrated ? Color.white : GlassPalette.ink)
                    .background(
                        tracker.isCalibrated ? GlassPalette.ink : Color.white.opacity(0.76),
                        in: Capsule()
                    )
                    .overlay(
                        Capsule()
                            .strokeBorder(tracker.isCalibrated ? GlassPalette.ink : GlassPalette.edge, lineWidth: 1)
                    )
                }
                .contextMenu {
                    Button("キャリブレーションをリセット", role: .destructive) {
                        tracker.resetCalibration()
                    }
                }
            }

            if let error = tracker.networkStats.lastError {
                Text(error)
                    .font(.caption2)
                    .foregroundStyle(GlassPalette.stopRedBot)
                    .frame(maxWidth: .infinity, alignment: .leading)
            } else if tracker.networkStats.isStreaming {
                HStack {
                    Text("送信済み: \(tracker.networkStats.packetsSent) packets")
                    Spacer()
                    Text(String(format: "%.1f KB/s", Double(tracker.networkStats.bytesPerSecond) / 1024.0))
                }
                .font(.system(size: 11, design: .monospaced))
                .foregroundStyle(GlassPalette.inkMuted)
            }
        }
        .padding(14)
        .liquidGlassCard(cornerRadius: 22)
    }
}

// MARK: - Optimization Settings Sheet

private struct SettingsSheet: View {
    @Binding var config: TrackerConfig
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section("手のトラッキング方式") {
                    Picker("検出モード", selection: $config.handMode) {
                        ForEach(HandTrackingMode.allCases) { mode in
                            Text(mode.displayName).tag(mode)
                        }
                    }

                    if config.handMode == .greenLED {
                        VStack(alignment: .leading, spacing: 4) {
                            HStack {
                                Text("緑の感度しきい値")
                                Spacer()
                                Text("\(Int(config.ledGreenThreshold))")
                                    .font(.caption.monospaced())
                                    .foregroundStyle(.secondary)
                            }
                            Slider(value: $config.ledGreenThreshold, in: 15...120, step: 1)
                                .tint(GlassPalette.ink)
                            Text("低い＝反応しやすい / 高い＝誤検出を減らす")
                                .font(.caption2)
                                .foregroundStyle(.secondary)
                        }

                        VStack(alignment: .leading, spacing: 4) {
                            HStack {
                                Text("明るさ下限（Y）")
                                Spacer()
                                Text("\(Int(config.ledMinBrightness))")
                                    .font(.caption.monospaced())
                                    .foregroundStyle(.secondary)
                            }
                            Slider(value: $config.ledMinBrightness, in: 40...240, step: 2)
                                .tint(GlassPalette.ink)
                            Text("暗い緑の背景を拾う場合は上げてください")
                                .font(.caption2)
                                .foregroundStyle(.secondary)
                        }
                    }
                }

                Section("軸の調整（手 / LED）") {
                    Toggle("左右反転（X軸）", isOn: $config.invertHandX)
                    Toggle("上下反転（Y軸）", isOn: $config.invertHandY)
                    Toggle("X / Y 軸を入れ替え（横置き用）", isOn: $config.swapHandXY)
                }

                Section("軸の調整（顔）") {
                    Toggle("左右の向き反転（Yaw）", isOn: $config.invertFaceYaw)
                    Toggle("上下の向き反転（Pitch）", isOn: $config.invertFacePitch)
                    Toggle("傾き反転（Roll）", isOn: $config.invertFaceRoll)
                    Toggle("顔位置の左右反転（X軸）", isOn: $config.invertFaceX)
                    Toggle("顔位置の上下反転（Y軸）", isOn: $config.invertFaceY)

                    Button("軸設定を初期値に戻す", role: .destructive) {
                        config.resetAxes()
                    }
                }

                Section("推論の最適化プリセット（カメラは常時60Hz）") {
                    Picker("モード", selection: $config.preset) {
                        ForEach(PerformancePreset.allCases) { preset in
                            Text(preset.displayName).tag(preset)
                        }
                    }
                    .pickerStyle(.inline)

                    Text(config.preset.shortDescription)
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }

                Section("軽量化オプション") {
                    Picker("検出する手の最大数", selection: $config.maxHands) {
                        Text("片手のみ（最軽量）").tag(1)
                        Text("両手（2本）").tag(2)
                    }

                    Toggle("発熱時に自動で推論頻度を抑制", isOn: $config.autoThermalThrottle)
                    Toggle("60Hz定周期でUDP送信（補完送信）", isOn: $config.emitEveryCameraFrame)
                    Toggle("One Euro Filter（低遅延スムージング）", isOn: $config.enableSmoothing)
                }

                Section("カメラ設定") {
                    Toggle("フロントカメラを使用", isOn: $config.useFrontCamera)
                    if config.useFrontCamera {
                        Toggle("フロントカメラ座標を左右ミラー", isOn: $config.mirrorFrontCamera)
                    }
                }
            }
            .tint(GlassPalette.ink)
            .navigationTitle("軸・トラッキング設定")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("完了") { dismiss() }
                        .fontWeight(.semibold)
                        .foregroundStyle(GlassPalette.ink)
                }
            }
        }
    }
}
