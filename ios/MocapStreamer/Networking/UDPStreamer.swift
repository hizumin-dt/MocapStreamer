import Foundation
import Network
import os

/// Snapshot of UDP network streaming metrics for UI telemetry.
struct NetworkStats: Sendable {
    var isStreaming: Bool = false
    var sentFPS: Double = 0
    var packetsSent: UInt64 = 0
    var bytesPerSecond: Int = 0
    var lastError: String?
}

/// Low-overhead UDP JSON streamer built on Apple's Network.framework.
/// Encodes and sends packets on a dedicated background queue so it never blocks the camera or UI thread.
final class UDPStreamer: @unchecked Sendable {
    private let sendQueue = DispatchQueue(label: "com.mocapstreamer.udp", qos: .userInteractive)

    private var connection: NWConnection?
    private var isActive: Bool = false
    private var totalPacketsSent: UInt64 = 0
    private var windowPacketCount: Int = 0
    private var windowByteCount: Int = 0
    private var windowStartTime: CFAbsoluteTime = CFAbsoluteTimeGetCurrent()
    private var currentSentFPS: Double = 0
    private var currentBytesPerSec: Int = 0
    private var lastErrorMessage: String?

    private let lock = OSAllocatedUnfairLock()
    private var statsHandler: (@Sendable (NetworkStats) -> Void)?

    func setStatsHandler(_ handler: @escaping @Sendable (NetworkStats) -> Void) {
        lock.withLock {
            statsHandler = handler
        }
    }

    func start(host: String, port: UInt16) {
        let trimmedHost = host.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmedHost.isEmpty, let nwPort = NWEndpoint.Port(rawValue: port) else {
            publishStats(error: "無効なIPアドレスまたはポート番号です")
            return
        }

        sendQueue.async { [weak self] in
            guard let self else { return }
            self.teardownConnectionOnQueue()

            let params = NWParameters.udp
            params.serviceClass = .interactiveVideo // Low-latency QoS hint for Wi-Fi
            params.allowLocalEndpointReuse = true

            let endpoint = NWEndpoint.hostPort(host: NWEndpoint.Host(trimmedHost), port: nwPort)
            let conn = NWConnection(to: endpoint, using: params)

            conn.stateUpdateHandler = { [weak self] state in
                guard let self else { return }
                switch state {
                case .ready:
                    self.lastErrorMessage = nil
                    self.publishStatsOnQueue()
                case .failed(let error):
                    self.lastErrorMessage = "UDPエラー: \(error.localizedDescription)"
                    self.publishStatsOnQueue()
                case .waiting(let error):
                    self.lastErrorMessage = "接続待機中: \(error.localizedDescription)"
                    self.publishStatsOnQueue()
                default:
                    break
                }
            }

            self.connection = conn
            self.isActive = true
            self.totalPacketsSent = 0
            self.windowPacketCount = 0
            self.windowByteCount = 0
            self.windowStartTime = CFAbsoluteTimeGetCurrent()
            self.currentSentFPS = 0
            self.currentBytesPerSec = 0
            self.lastErrorMessage = nil

            conn.start(queue: self.sendQueue)
            self.publishStatsOnQueue()
        }
    }

    func stop() {
        sendQueue.async { [weak self] in
            guard let self else { return }
            self.teardownConnectionOnQueue()
            self.isActive = false
            self.currentSentFPS = 0
            self.currentBytesPerSec = 0
            self.publishStatsOnQueue()
        }
    }

    /// Fire-and-forget enqueue of a motion packet using zero-reflection JSON encoding and .idempotent UDP send.
    func send(_ packet: MotionPacket) {
        sendQueue.async { [weak self] in
            guard let self, self.isActive, let conn = self.connection else { return }

            let data = Self.encodeCompactJSON(packet)
            // .idempotent lets Network.framework avoid per-packet completion tracking overhead on UDP.
            conn.send(content: data, completion: .idempotent)

            self.totalPacketsSent &+= 1
            self.windowPacketCount += 1
            self.windowByteCount += data.count

            let now = CFAbsoluteTimeGetCurrent()
            let elapsed = now - self.windowStartTime
            if elapsed >= 0.5 {
                self.currentSentFPS = Double(self.windowPacketCount) / elapsed
                self.currentBytesPerSec = Int(Double(self.windowByteCount) / elapsed)
                self.windowPacketCount = 0
                self.windowByteCount = 0
                self.windowStartTime = now
                self.publishStatsOnQueue()
            }
        }
    }

    /// Manual compact JSON serialization avoiding Codable/JSONEncoder reflection overhead.
    private static func encodeCompactJSON(_ p: MotionPacket) -> Data {
        var json = String()
        json.reserveCapacity(320)
        json.append("{\"v\":")
        json.append(String(p.v))
        json.append(",\"seq\":")
        json.append(String(p.seq))
        json.append(",\"ts\":")
        json.append(String(p.ts))
        json.append(",\"fps\":")
        json.append(String(p.fps))
        json.append(",\"face\":{\"detected\":")
        json.append(p.face.detected ? "true" : "false")
        json.append(",\"yaw\":")
        json.append(String(p.face.yaw))
        json.append(",\"pitch\":")
        json.append(String(p.face.pitch))
        json.append(",\"roll\":")
        json.append(String(p.face.roll))
        json.append(",\"x\":")
        json.append(String(p.face.x))
        json.append(",\"y\":")
        json.append(String(p.face.y))
        json.append(",\"size\":")
        json.append(String(p.face.size))
        json.append(",\"conf\":")
        json.append(String(p.face.conf))
        json.append("},\"hands\":[")
        for (i, h) in p.hands.enumerated() {
            if i > 0 { json.append(",") }
            json.append("{\"side\":\"")
            json.append(h.side)
            json.append("\",\"x\":")
            json.append(String(h.x))
            json.append(",\"y\":")
            json.append(String(h.y))
            json.append(",\"wrist_x\":")
            json.append(String(h.wristX))
            json.append(",\"wrist_y\":")
            json.append(String(h.wristY))
            json.append(",\"size\":")
            json.append(String(h.size))
            json.append(",\"pinch\":")
            json.append(String(h.pinch))
            json.append(",\"openness\":")
            json.append(String(h.openness))
            json.append(",\"conf\":")
            json.append(String(h.conf))
            json.append("}")
        }
        json.append("]}")
        return Data(json.utf8)
    }

    private func teardownConnectionOnQueue() {
        connection?.stateUpdateHandler = nil
        connection?.cancel()
        connection = nil
    }

    private func publishStats(error: String?) {
        sendQueue.async { [weak self] in
            guard let self else { return }
            self.lastErrorMessage = error
            self.publishStatsOnQueue()
        }
    }

    private func publishStatsOnQueue() {
        let stats = NetworkStats(
            isStreaming: isActive,
            sentFPS: currentSentFPS,
            packetsSent: totalPacketsSent,
            bytesPerSecond: currentBytesPerSec,
            lastError: lastErrorMessage
        )
        let handler = lock.withLock { statsHandler }
        handler?(stats)
    }
}
