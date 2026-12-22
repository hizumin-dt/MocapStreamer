import SwiftUI
import UIKit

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
            Color.black.ignoresSafeArea()

            VStack(spacing: 10) {
                telemetryHeader
                cameraStage
                liveDataStrip
                connectionControlPanel
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 8)
        }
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
        }
    }

    // MARK: - Top Telemetry HUD

    private var telemetryHeader: some View {
        HStack(spacing: 8) {
            metricPill(
                title: "CAM",
                value: String(format: "%.0fHz", tracker.telemetry.captureFPS),
                tint: tracker.telemetry.captureFPS >= 55 ? .green : .yellow
            )
            metricPill(
                title: "UDP",
                value: tracker.networkStats.isStreaming
                    ? String(format: "%.0fHz", tracker.networkStats.sentFPS)
                    : "OFF",
                tint: tracker.networkStats.isStreaming ? .cyan : .gray
            )
            metricPill(
                title: "推論",
                value: String(format: "%.1fms", tracker.telemetry.inferenceMs),
                tint: tracker.telemetry.inferenceMs < 12 ? .green : .orange
            )
            metricPill(
                title: "温度",
                value: tracker.telemetry.thermalLabel,
                tint: tracker.telemetry.thermalWarning ? .red : .green
            )

            Spacer()

            Button {
                showSettings = true
            } label: {
                Image(systemName: "slider.horizontal.3")
                    .font(.system(size: 16, weight: .semibold))
                    .foregroundStyle(.white)
                    .padding(8)
                    .background(Color.white.opacity(0.14), in: Circle())
            }
            .accessibilityLabel("最適化設定")
        }
    }

    private func metricPill(title: String, value: String, tint: Color) -> some View {
        VStack(alignment: .leading, spacing: 1) {
            Text(title)
                .font(.system(size: 9, weight: .bold, design: .monospaced))
                .foregroundStyle(.secondary)
            Text(value)
                .font(.system(size: 12, weight: .bold, design: .monospaced))
                .foregroundStyle(tint)
                .lineLimit(1)
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 5)
        .background(Color.white.opacity(0.08), in: RoundedRectangle(cornerRadius: 8))
    }

    // MARK: - Camera Preview & Power Save Stage

    private var cameraStage: some View {
        ZStack {
            if let err = tracker.permissionError {
                VStack(spacing: 10) {
                    Image(systemName: "camera.fill.badge.ellipsis")
                        .font(.system(size: 36))
                        .foregroundStyle(.orange)
                    Text(err)
                        .font(.callout)
                        .multilineTextAlignment(.center)
                        .foregroundStyle(.white.opacity(0.9))
                }
                .padding()
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .background(Color.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 16))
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
                .clipShape(RoundedRectangle(cornerRadius: 16))
                .overlay(
                    RoundedRectangle(cornerRadius: 16)
                        .stroke(tracker.networkStats.isStreaming ? Color.cyan.opacity(0.6) : Color.white.opacity(0.15), lineWidth: 1.5)
                )
            } else {
                VStack(spacing: 10) {
                    Image(systemName: "bolt.shield.fill")
                        .font(.system(size: 38))
                        .foregroundStyle(.green)
                    Text("プレビューOFF（省電力モード）")
                        .font(.headline)
                    Text("カメラとUDP送信はバックグラウンドで継続中です")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                    Text("\(tracker.telemetry.activeResolution) • \(tracker.telemetry.effectivePreset.displayName)")
                        .font(.caption2.monospaced())
                        .foregroundStyle(.cyan)
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .background(Color.white.opacity(0.05), in: RoundedRectangle(cornerRadius: 16))
            }

            // Floating quick actions on preview stage
            VStack {
                HStack {
                    Text("\(tracker.telemetry.activeResolution) • \(tracker.telemetry.effectivePreset.displayName)")
                        .font(.system(size: 10, weight: .semibold, design: .monospaced))
                        .padding(.horizontal, 8)
                        .padding(.vertical, 4)
                        .background(.ultraThinMaterial, in: Capsule())

                    Spacer()

                    Button {
                        showPreview.toggle()
                    } label: {
                        Label(showPreview ? "画面OFF" : "画面ON", systemImage: showPreview ? "eye.slash" : "eye")
                            .font(.caption2.weight(.semibold))
                            .padding(.horizontal, 9)
                            .padding(.vertical, 5)
                            .background(.ultraThinMaterial, in: Capsule())
                    }

                    Button {
                        tracker.config.useFrontCamera.toggle()
                    } label: {
                        Image(systemName: "arrow.triangle.2.circlepath.camera")
                            .font(.caption.weight(.semibold))
                            .padding(7)
                            .background(.ultraThinMaterial, in: Circle())
                    }
                }
                .padding(10)

                Spacer()
            }
        }
        .frame(maxHeight: .infinity)
    }

    // MARK: - Live Tracking Readout

    private var liveDataStrip: some View {
        HStack(spacing: 8) {
            // Face orientation card
            VStack(alignment: .leading, spacing: 3) {
                HStack {
                    Text("FACE")
                        .font(.system(size: 10, weight: .bold, design: .monospaced))
                        .foregroundStyle(.cyan)
                    Spacer()
                    Text(tracker.telemetry.face.detected ? "検出" : "未検出")
                        .font(.system(size: 10, weight: .semibold))
                        .foregroundStyle(tracker.telemetry.face.detected ? .green : .secondary)
                }
                Text(String(
                    format: "Y:%+5.1f° P:%+5.1f° R:%+5.1f°",
                    tracker.telemetry.face.yaw,
                    tracker.telemetry.face.pitch,
                    tracker.telemetry.face.roll
                ))
                .font(.system(size: 11, weight: .medium, design: .monospaced))
                .foregroundStyle(.white)
            }
            .padding(8)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(Color.white.opacity(0.07), in: RoundedRectangle(cornerRadius: 10))

            // Hands / LED card
            VStack(alignment: .leading, spacing: 3) {
                HStack {
                    Text(tracker.config.handMode == .greenLED ? "LED" : "HANDS")
                        .font(.system(size: 10, weight: .bold, design: .monospaced))
                        .foregroundStyle(tracker.config.handMode == .greenLED ? Color.green : Color.orange)
                    Spacer()
                    Text(tracker.config.handMode == .greenLED
                         ? (tracker.telemetry.hands.isEmpty ? "未検出" : "ロック")
                         : "\(tracker.telemetry.hands.count)/\(tracker.config.maxHands)")
                        .font(.system(size: 10, weight: .semibold, design: .monospaced))
                        .foregroundStyle(tracker.telemetry.hands.isEmpty ? Color.gray : Color.green)
                }
                if let primary = tracker.telemetry.hands.first {
                    if tracker.config.handMode == .greenLED {
                        Text(String(
                            format: "X:%.2f Y:%.2f Z:%.2f",
                            primary.x,
                            primary.y,
                            primary.size
                        ))
                        .font(.system(size: 11, weight: .medium, design: .monospaced))
                        .foregroundStyle(.white)
                    } else {
                        Text(String(
                            format: "%@ (%.2f,%.2f) Z:%.2f",
                            primary.side.prefix(1).uppercased(),
                            primary.x,
                            primary.y,
                            primary.size
                        ))
                        .font(.system(size: 11, weight: .medium, design: .monospaced))
                        .foregroundStyle(.white)
                    }
                } else {
                    Text(tracker.config.handMode == .greenLED ? "緑LEDを映してください" : "手をカメラに映してください")
                        .font(.system(size: 11))
                        .foregroundStyle(.secondary)
                }
            }
            .padding(8)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(Color.white.opacity(0.07), in: RoundedRectangle(cornerRadius: 10))
        }
    }

    // MARK: - UDP Connection & Calibration Controls

    private var connectionControlPanel: some View {
        VStack(spacing: 8) {
            HStack(spacing: 8) {
                VStack(alignment: .leading, spacing: 2) {
                    Text("PC IPアドレス")
                        .font(.caption2)
                        .foregroundStyle(.secondary)
                    TextField("192.168.1.10", text: $pcHost)
                        .keyboardType(.decimalPad)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .focused($focusedField, equals: .host)
                        .font(.system(size: 14, weight: .semibold, design: .monospaced))
                        .padding(.horizontal, 10)
                        .padding(.vertical, 8)
                        .background(Color.white.opacity(0.1), in: RoundedRectangle(cornerRadius: 8))
                }

                VStack(alignment: .leading, spacing: 2) {
                    Text("ポート")
                        .font(.caption2)
                        .foregroundStyle(.secondary)
                    TextField("9000", text: $pcPortText)
                        .keyboardType(.numberPad)
                        .focused($focusedField, equals: .port)
                        .font(.system(size: 14, weight: .semibold, design: .monospaced))
                        .frame(width: 78)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 8)
                        .background(Color.white.opacity(0.1), in: RoundedRectangle(cornerRadius: 8))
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
                    HStack {
                        Image(systemName: tracker.networkStats.isStreaming ? "stop.fill" : "paperplane.fill")
                        Text(tracker.networkStats.isStreaming ? "UDP送信を停止" : "PCへUDP送信開始")
                            .fontWeight(.bold)
                    }
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 12)
                    .background(
                        tracker.networkStats.isStreaming ? Color.red : Color.cyan,
                        in: RoundedRectangle(cornerRadius: 12)
                    )
                    .foregroundStyle(tracker.networkStats.isStreaming ? .white : .black)
                }

                Button {
                    tracker.calibrateNeutralHeadPose()
                } label: {
                    VStack(spacing: 2) {
                        Image(systemName: "scope")
                        Text("正面基準")
                            .font(.caption2.weight(.bold))
                    }
                    .frame(width: 74)
                    .padding(.vertical, 8)
                    .background(
                        tracker.isCalibrated ? Color.green.opacity(0.28) : Color.white.opacity(0.14),
                        in: RoundedRectangle(cornerRadius: 12)
                    )
                    .foregroundStyle(.white)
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
                    .foregroundStyle(.red)
                    .frame(maxWidth: .infinity, alignment: .leading)
            } else if tracker.networkStats.isStreaming {
                HStack {
                    Text("送信済み: \(tracker.networkStats.packetsSent) packets")
                    Spacer()
                    Text(String(format: "%.1f KB/s", Double(tracker.networkStats.bytesPerSecond) / 1024.0))
                }
                .font(.system(size: 11, design: .monospaced))
                .foregroundStyle(.secondary)
            }
        }
        .padding(10)
        .background(Color.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 14))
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
            .navigationTitle("軸・トラッキング設定")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("完了") { dismiss() }
                }
            }
        }
    }
}
