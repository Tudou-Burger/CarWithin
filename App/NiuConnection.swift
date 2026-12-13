import Foundation

/// 小牛（NIU）NX 系列 5 寸 TFT 仪表投屏。
///
/// 协议来自社区 PR xmz28/CarWithin#326 的安卓实现：TCP 11119，先发探针包，
/// 隔 350 ms 发握手包，仪表回 `06 07` 后再隔 220 ms 重发一次握手。
/// 视频按 17 字节头 `5a a5 [len] 03 05 … 24 位总长 … 片数倒计数` + 4096 字节切片 + `00 00 96` 尾部下发；
/// 关键帧的 SPS level_idc 强制改成 22（Level 2.2），仪表只认这个下限。
final class NiuConnection {
    enum NiuError: LocalizedError {
        case malformed(String)
        case handshakeTimeout
        case notStarted
        case closed

        var errorDescription: String? {
            switch self {
            case .malformed(let detail): return CWL("小牛仪表报文异常（{1}）", [detail])
            case .handshakeTimeout: return CWL("小牛仪表未完成握手")
            case .notStarted: return CWL("小牛仪表连接尚未建立")
            case .closed: return CWL("小牛会话已停止")
            }
        }
    }

    static let port: UInt16 = 11119

    private static let probe = Data([0x5a, 0xa5, 0x00, 0x0a, 0x05, 0x09, 0x00, 0x00, 0x00, 0x00, 0x01, 0x1c, 0xd3, 0x96])
    private static let handshake = Data([0x5a, 0xa5, 0x00, 0x06, 0x05, 0x07, 0x00, 0x34, 0x68, 0x96])
    /// 仪表按 4096 字节整片接收，超过就会丢片。
    private static let maximumChunk = 4096
    /// 社区 PR 实测约 1.2 Mbps 才不卡死，这里按 150 KB/s 限速。
    private static let maximumBytesPerSecond = 150_000

    private let localAddress: String
    private let targetAddress: String
    private let log: (String) -> Void
    private let writeLock = NSLock()
    private var socket: TailingSocket?
    private var closed = false
    private var windowStart = 0.0
    private var windowBytes = 0

    init(local: String, target: String, log: @escaping (String) -> Void) {
        localAddress = local
        targetAddress = target
        self.log = log
    }

    deinit { close() }

    func start(width: Int, height: Int) throws -> (Int, Int) {
        let socket = try TailingSocket.create()
        do {
            try socket.connect(localIP: localAddress, remoteIP: targetAddress, port: Self.port, timeout: 4)
            self.socket = socket
            log("小牛仪表 TCP \(targetAddress):\(Self.port) 已连接")
            try socket.write(Self.probe)
            Thread.sleep(forTimeInterval: 0.35)
            try socket.write(Self.handshake)
            try awaitHandshake(socket)
            Thread.sleep(forTimeInterval: 0.22)
            try socket.write(Self.handshake)
        } catch {
            socket.close()
            self.socket = nil
            throw error
        }
        log("小牛仪表握手完成，按 \(width)×\(height) 投屏")
        return (width, height)
    }

    private func awaitHandshake(_ socket: TailingSocket) throws {
        let deadline = ProcessInfo.processInfo.systemUptime + 8
        while !closed {
            let remaining = deadline - ProcessInfo.processInfo.systemUptime
            guard remaining > 0 else { throw NiuError.handshakeTimeout }
            let header: Data
            do {
                header = try socket.readExactly(4, timeout: max(0.3, remaining))
            } catch {
                throw NiuError.handshakeTimeout
            }
            guard header.count == 4,
                  header[header.startIndex] == 0x5a,
                  header[header.startIndex + 1] == 0xa5 else { continue }
            let length = Int(header[header.startIndex + 2]) << 8 | Int(header[header.startIndex + 3])
            guard length >= 2, length <= 8192 else {
                throw NiuError.malformed("长度字段 \(length)")
            }
            let body: Data
            do {
                body = try socket.readExactly(length, timeout: max(0.3, min(remaining, 2)))
            } catch {
                throw NiuError.malformed("握回报文不完整")
            }
            guard body.count >= 2 else { throw NiuError.malformed("握回报文过短") }
            if body[body.startIndex] == 0x06, body[body.startIndex + 1] == 0x07 { return }
        }
        throw NiuError.closed
    }

    func send(_ annexB: Data, isKeyframe: Bool) throws {
        guard !closed else { throw NiuError.closed }
        guard let socket else { throw NiuError.notStarted }
        guard !annexB.isEmpty else { return }
        let payload = isKeyframe ? Self.patchSPSLevel(annexB, level: 22) : annexB
        let total = payload.count
        let count = (total + Self.maximumChunk - 1) / Self.maximumChunk
        for index in 0..<count {
            let start = index * Self.maximumChunk
            let end = min(start + Self.maximumChunk, total)
            let chunk = payload[start..<end]
            var packet = Data(capacity: 20 + chunk.count)
            packet.append(contentsOf: [0x5a, 0xa5])
            let field = UInt16(16 + chunk.count)
            packet.append(UInt8(field >> 8)); packet.append(UInt8(field & 0xff))
            packet.append(contentsOf: [0x03, 0x05])
            packet.append(contentsOf: [0, 0, 0, 0, 0, 0])
            packet.append(UInt8((total >> 16) & 0xff))
            packet.append(UInt8((total >> 8) & 0xff))
            packet.append(UInt8(total & 0xff))
            let remaining = UInt16(count - 1 - index)
            packet.append(UInt8(remaining >> 8)); packet.append(UInt8(remaining & 0xff))
            packet.append(contentsOf: chunk)
            packet.append(contentsOf: [0x00, 0x00, 0x96])
            throttle(packet.count)
            try write(packet, socket: socket)
        }
    }

    private func write(_ data: Data, socket: TailingSocket) throws {
        writeLock.lock()
        defer { writeLock.unlock() }
        try socket.write(data)
    }

    /// 滑动窗口限速：单次最多睡 15 ms，避免把出帧线程整段卡死。
    private func throttle(_ bytes: Int) {
        let now = ProcessInfo.processInfo.systemUptime
        if now - windowStart >= 1 {
            windowStart = now
            windowBytes = 0
        }
        windowBytes += bytes
        guard windowBytes > Self.maximumBytesPerSecond else { return }
        let excess = windowBytes - Self.maximumBytesPerSecond
        let milliseconds = min(15.0, Double(excess) * 1000 / Double(Self.maximumBytesPerSecond))
        if milliseconds > 0 { Thread.sleep(forTimeInterval: milliseconds / 1000) }
    }

    /// 把 SPS 的 level_idc 改成固定值。iOS 编码器最低只能给到 Baseline 3.0，仪表只认 2.2。
    static func patchSPSLevel(_ annexB: Data, level: UInt8) -> Data {
        let bytes = [UInt8](annexB)
        var index = 0
        while index + 4 < bytes.count {
            let startLength: Int
            if bytes[index] == 0, bytes[index + 1] == 0, bytes[index + 2] == 0, bytes[index + 3] == 1 {
                startLength = 4
            } else if bytes[index] == 0, bytes[index + 1] == 0, bytes[index + 2] == 1 {
                startLength = 3
            } else {
                index += 1
                continue
            }
            let nalStart = index + startLength
            guard nalStart + 4 < bytes.count else { break }
            let type = bytes[nalStart] & 0x1f
            if type == 7, bytes[nalStart + 3] != level {
                var patched = bytes
                patched[nalStart + 3] = level
                return Data(patched)
            }
            index = nalStart + 1
        }
        return annexB
    }

    func checkHealth() throws {
        if closed { throw NiuError.closed }
    }

    func close() {
        closed = true
        socket?.close()
        socket = nil
    }
}
