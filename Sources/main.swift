import Cocoa
import Darwin
import IOKit
import ServiceManagement

// MARK: - CPU

struct Ticks { var user: UInt64; var system: UInt64; var idle: UInt64; var nice: UInt64 }

func readCPUTicks() -> Ticks? {
    var numCPU: natural_t = 0
    var info: processor_info_array_t? = nil
    var infoCount: mach_msg_type_number_t = 0
    let r = host_processor_info(mach_host_self(), PROCESSOR_CPU_LOAD_INFO, &numCPU, &info, &infoCount)
    guard r == KERN_SUCCESS, let info = info else { return nil }
    var t = Ticks(user: 0, system: 0, idle: 0, nice: 0)
    let stride = Int(CPU_STATE_MAX)
    for i in 0..<Int(numCPU) {
        t.user   += UInt64(UInt32(bitPattern: info[i * stride + Int(CPU_STATE_USER)]))
        t.system += UInt64(UInt32(bitPattern: info[i * stride + Int(CPU_STATE_SYSTEM)]))
        t.idle   += UInt64(UInt32(bitPattern: info[i * stride + Int(CPU_STATE_IDLE)]))
        t.nice   += UInt64(UInt32(bitPattern: info[i * stride + Int(CPU_STATE_NICE)]))
    }
    vm_deallocate(mach_task_self_,
                  vm_address_t(UInt(bitPattern: info)),
                  vm_size_t(infoCount) * vm_size_t(MemoryLayout<integer_t>.stride))
    return t
}

// MARK: - Temperature (AppleSMC)

/// 通过 AppleSMC 用户客户端读取温度传感器（已在本机实测可用的结构布局）。
/// SMCKeyData_t 80 字节: key@0 vers@4 pLimit@12 dataSize@28 dataType@32
///   dataAttributes@36 result@40 status@41 data8@42 data32@44 bytes@48
final class SMCTemperatureReader {
    private static let structSize = 80
    private static let oKey: Int = 0
    private static let oDataSize: Int = 28
    private static let oDataType: Int = 32
    private static let oResult: Int = 40
    private static let oData8: Int = 42
    private static let oData32: Int = 44
    private static let oBytes: Int = 48

    private static let kSMCReadKey: UInt8 = 5
    private static let kSMCReadKeyInfo: UInt8 = 9

    private var connected = false
    private var conn: io_connect_t = 0

    // Apple 封装(Package)温度键，取最大值作为 CPU 温度；Intel 机型补充 TC 键。
    private static let sensorKeys: [String] = [
        "Tp01", "Tp05", "Tp08", "Tp09", "Tp0D", "Tp0H", "Tp0j", "Tp0k", "Tp0l", "Tp0m",
        "Tp0q", "Tp0r", "Tp0t", "Tp0v", "Tp0w", "Tp2a", "Tp2b", "Tp2c", "Tp2d", "Tp2e",
        "Tp2f", "Tp2g", "Tp2h",
        "TC0D", "TC0E", "TC0F", "TC0P", "TC0T", "TCXC", "TC01", "TC09"
    ]

    init() {
        let svc = IOServiceGetMatchingService(kIOMainPortDefault,
                                              IOServiceMatching("AppleSMC"))
        guard svc != 0 else { return }
        defer { IOObjectRelease(svc) }
        connected = IOServiceOpen(svc, mach_task_self_, 0, &conn) == KERN_SUCCESS
    }

    deinit { if connected { IOServiceClose(conn) } }

    private static func u32(_ p: UnsafeMutableRawPointer, _ off: Int) -> UnsafeMutablePointer<UInt32> {
        p.advanced(by: off).assumingMemoryBound(to: UInt32.self)
    }

    private func call(_ inBuf: UnsafeMutableRawPointer, _ outBuf: UnsafeMutableRawPointer) -> Bool {
        var outSize = Self.structSize
        let r = IOConnectCallStructMethod(conn, 2, inBuf, Self.structSize, outBuf, &outSize)
        guard r == KERN_SUCCESS else { return false }
        return outBuf.advanced(by: Self.oResult).assumingMemoryBound(to: UInt8.self).pointee == 0
    }

    private func readKey(_ name: String) -> Double? {
        guard connected, name.utf8.count == 4,
              let inBuf = malloc(Self.structSize),
              let outBuf = malloc(Self.structSize) else { return nil }
        defer { free(inBuf); free(outBuf) }

        let key = name.utf8.reduce(0 as UInt32) { ($0 << 8) | UInt32($1) }

        // Step 1: key info (type + size)
        bzero(inBuf, Self.structSize)
        Self.u32(inBuf, Self.oKey).pointee = key
        inBuf.advanced(by: Self.oData8).assumingMemoryBound(to: UInt8.self).pointee = Self.kSMCReadKeyInfo
        guard call(inBuf, outBuf) else { return nil }
        let size = Self.u32(outBuf, Self.oDataSize).pointee
        let type = Self.u32(outBuf, Self.oDataType).pointee
        guard size > 0, size <= 32 else { return nil }   // 防御: 非法元数据直接丢弃

        // Step 2: read value
        bzero(inBuf, Self.structSize)
        Self.u32(inBuf, Self.oKey).pointee = key
        Self.u32(inBuf, Self.oDataSize).pointee = size
        inBuf.advanced(by: Self.oData8).assumingMemoryBound(to: UInt8.self).pointee = Self.kSMCReadKey
        guard call(inBuf, outBuf) else { return nil }

        let b = outBuf.advanced(by: Self.oBytes)
        switch type {
        case Self.fcc("flt "):
            guard size >= 4 else { return nil }
            let f = b.assumingMemoryBound(to: Float32.self).pointee
            guard f.isFinite else { return nil }
            return Double(f)
        case Self.fcc("sp78"):
            guard size >= 2 else { return nil }
            let hi = UInt16(b.assumingMemoryBound(to: UInt8.self).pointee)
            let lo = UInt16(b.advanced(by: 1).assumingMemoryBound(to: UInt8.self).pointee)
            return Double(Int16(bitPattern: (hi << 8) | lo)) / 256.0
        case Self.fcc("ioft"):
            guard size >= 8 else { return nil }
            let d = b.assumingMemoryBound(to: Double.self).pointee
            guard d.isFinite else { return nil }
            return d
        default:
            return nil
        }
    }

    private static func fcc(_ s: String) -> UInt32 {
        s.utf8.reduce(0 as UInt32) { ($0 << 8) | UInt32($1) }
    }

    /// 全部可用封装传感器中的最高温度；无有效读数返回 nil。
    func packageTemperatureCelsius() -> Double? {
        var best: Double? = nil
        for k in Self.sensorKeys {
            guard let v = readKey(k), v > 0, v < 120 else { continue }
            if best == nil || v > best! { best = v }
        }
        return best
    }
}

// MARK: - Memory

struct MemInfo {
    var used: UInt64; var total: UInt64
    var app: UInt64; var wired: UInt64; var compressed: UInt64; var free: UInt64
}

func readMemory() -> MemInfo? {
    var stats = vm_statistics64()
    var count = mach_msg_type_number_t(
        MemoryLayout<vm_statistics64_data_t>.stride / MemoryLayout<integer_t>.stride)
    let kr = withUnsafeMutablePointer(to: &stats) {
        $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) {
            host_statistics64(mach_host_self(), HOST_VM_INFO64, $0, &count)
        }
    }
    guard kr == KERN_SUCCESS else { return nil }
    let page       = UInt64(vm_kernel_page_size)
    let internal_  = UInt64(stats.internal_page_count)
    let purgeable  = UInt64(stats.purgeable_count)
    let app        = (internal_ > purgeable ? internal_ - purgeable : 0) * page
    let wired      = UInt64(stats.wire_count) * page
    let compressed = UInt64(stats.compressor_page_count) * page
    let free       = UInt64(stats.free_count) * page
    return MemInfo(used: app + wired + compressed,
                   total: ProcessInfo.processInfo.physicalMemory,
                   app: app, wired: wired, compressed: compressed, free: free)
}

// MARK: - Network  (sysctl NET_RT_IFLIST2 — 64-bit counters, all non-loopback interfaces)

struct NetBytes { var sent: UInt64; var recv: UInt64 }

func readNetworkBytes() -> NetBytes? {
    var mib: [Int32] = [CTL_NET, PF_ROUTE, 0, 0, NET_RT_IFLIST2, 0]
    var len = 0
    guard sysctl(&mib, 6, nil, &len, nil, 0) == 0, len > 0 else { return nil }
    var buf = [UInt8](repeating: 0, count: len)
    guard sysctl(&mib, 6, &buf, &len, nil, 0) == 0 else { return nil }

    var sent: UInt64 = 0
    var recv: UInt64 = 0
    var offset = 0

    while offset + MemoryLayout<if_msghdr>.size <= len {
        let (msglen, msgtype) = buf.withUnsafeBytes { raw -> (Int, UInt8) in
            let hdr = raw.load(fromByteOffset: offset, as: if_msghdr.self)
            return (Int(hdr.ifm_msglen), hdr.ifm_type)
        }
        guard msglen > 0 else { break }

        if msgtype == RTM_IFINFO2,
           offset + MemoryLayout<if_msghdr2>.size <= len {
            let msg2 = buf.withUnsafeBytes { raw in
                raw.load(fromByteOffset: offset, as: if_msghdr2.self)
            }
            // skip loopback (IFF_LOOPBACK = 0x8)
            if (msg2.ifm_flags & Int32(IFF_LOOPBACK)) == 0 {
                sent += msg2.ifm_data.ifi_obytes
                recv += msg2.ifm_data.ifi_ibytes
            }
        }
        offset += msglen
    }
    return NetBytes(sent: sent, recv: recv)
}

// MARK: - Formatters

func gb(_ b: UInt64) -> String {
    String(format: "%.2f GB", Double(b) / 1_073_741_824.0)
}

/// Long form for menu rows, e.g. "1.4 MB/s"
func netSpeedLong(_ bps: Double) -> String {
    switch bps {
    case ..<1_000:            return String(format: "%.0f B/s",  bps)
    case ..<1_000_000:        return String(format: "%.1f KB/s", bps / 1_000)
    case ..<1_000_000_000:    return String(format: "%.1f MB/s", bps / 1_000_000)
    default:                  return String(format: "%.2f GB/s", bps / 1_000_000_000)
    }
}

/// Compact form for the status bar, e.g. "1.4M"
func netSpeedShort(_ bps: Double) -> String {
    switch bps {
    case ..<1_000:            return String(format: "%.0fB",  bps)
    case ..<1_000_000:        return String(format: "%.0fK",  bps / 1_000)
    case ..<1_000_000_000:    return String(format: "%.1fM",  bps / 1_000_000)
    default:                  return String(format: "%.1fG",  bps / 1_000_000_000)
    }
}

// MARK: - AppDelegate

final class AppDelegate: NSObject, NSApplicationDelegate, NSMenuDelegate {
    let statusItem = NSStatusBar.system.statusItem(withLength: NSStatusItem.variableLength)
    let menu = NSMenu()
    var rows: [String: NSMenuItem] = [:]

    var prevTicks  = readCPUTicks()
    var prevNet    = readNetworkBytes()
    let smc        = SMCTemperatureReader()

    var cpuPct = 0.0, userPct = 0.0, sysPct = 0.0
    var tempC: Double? = nil
    var upSpeed = 0.0, downSpeed = 0.0
    var timer: Timer?
    var launchItem: NSMenuItem?

    // MARK: - Launch at Login (SMAppService, macOS 13+)

    private var isLaunchAtLoginEnabled: Bool {
        if #available(macOS 13.0, *) {
            return SMAppService.mainApp.status == .enabled
        }
        return false
    }

    @objc func toggleLaunchAtLogin() {
        guard #available(macOS 13.0, *) else { return }
        do {
            if SMAppService.mainApp.status == .enabled {
                try SMAppService.mainApp.unregister()
            } else {
                try SMAppService.mainApp.register()
            }
        } catch {
            NSSound.beep()
        }
        launchItem?.state = isLaunchAtLoginEnabled ? .on : .off
    }

    private func addRow(_ key: String, title: String = "...") {
        let it = NSMenuItem(title: title, action: nil, keyEquivalent: "")
        // autoenablesItems=false 下保持 enabled，文字颜色才由 attributedTitle 决定；
        // action 为 nil，点击无副作用。
        it.isEnabled = true
        menu.addItem(it)
        rows[key] = it
    }

    /// 只读行的文字：主行 labelColor、缩进明细行用略浅但仍够深的 secondaryLabelColor。
    private func setRow(_ key: String, _ s: String, emphasized: Bool = false) {
        guard let item = rows[key] else { return }
        let color: NSColor = emphasized ? .labelColor : .secondaryLabelColor
        item.attributedTitle = NSAttributedString(string: s, attributes: [.foregroundColor: color])
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
        // CPU section
        for k in ["cpu", "user", "system", "idle"] { addRow(k) }
        addRow("temp")
        menu.addItem(.separator())

        // Memory section
        for k in ["mem", "app", "wired", "comp", "free"] { addRow(k) }
        menu.addItem(.separator())

        // Network section
        addRow("net", title: "Network:")
        for k in ["up", "down"] { addRow(k) }
        menu.addItem(.separator())

        // Actions
        let launch = NSMenuItem(title: "Launch at Login",
                                action: #selector(toggleLaunchAtLogin),
                                keyEquivalent: "")
        launch.target = self
        launch.state = isLaunchAtLoginEnabled ? .on : .off
        menu.addItem(launch)
        launchItem = launch

        let am = NSMenuItem(title: "Open Activity Monitor",
                            action: #selector(openActivityMonitor),
                            keyEquivalent: "a")
        am.target = self
        menu.addItem(am)
        menu.addItem(NSMenuItem(title: "Quit",
                                action: #selector(NSApplication.terminate(_:)),
                                keyEquivalent: "q"))

        statusItem.menu = menu
        // 关闭自动置灰，否则只读行会被系统强制淡灰、颜色改不动
        menu.autoenablesItems = false
        menu.delegate = self
        tick()
        let t = Timer(timeInterval: 1.0, repeats: true) { [weak self] _ in self?.tick() }
        RunLoop.main.add(t, forMode: .common)
        timer = t
    }

    func menuNeedsUpdate(_ menu: NSMenu) {
        // 用户可能在「系统设置 → 通用 → 登录项」外部改动，打开时同步勾选状态
        launchItem?.state = isLaunchAtLoginEnabled ? .on : .off
    }

    @objc func openActivityMonitor() {
        NSWorkspace.shared.open(
            URL(fileURLWithPath: "/System/Applications/Utilities/Activity Monitor.app"))
    }

    func tick() {
        // ── CPU ──────────────────────────────────────────────────────────────
        if let now = readCPUTicks(), let p = prevTicks {
            let du = now.user   &- p.user
            let ds = now.system &- p.system
            let di = now.idle   &- p.idle
            let dn = now.nice   &- p.nice
            let total = du + ds + di + dn
            if total > 0 {
                userPct = Double(du + dn) / Double(total) * 100
                sysPct  = Double(ds)      / Double(total) * 100
                cpuPct  = userPct + sysPct
            }
            prevTicks = now
        }

        // ── Memory ───────────────────────────────────────────────────────────
        let mem    = readMemory()
        let memPct = mem.map { Double($0.used) / Double($0.total) * 100 } ?? 0

        // ── Network (bytes delta over the 1-second interval = bytes/sec) ─────
        if let now = readNetworkBytes(), let p = prevNet {
            upSpeed   = Double(now.sent >= p.sent ? now.sent - p.sent : 0)
            downSpeed = Double(now.recv >= p.recv ? now.recv - p.recv : 0)
            prevNet   = now
        }

        // ── Temperature (Apple SMC package sensors) ───────────────────────────
        tempC = smc.packageTemperatureCelsius()

        // ── Update menu items ─────────────────────────────────────────────────
        setRow("cpu",    String(format: "CPU: %.1f%%", cpuPct), emphasized: true)
        setRow("user",   String(format: "    User:   %.1f%%", userPct))
        setRow("system", String(format: "    System: %.1f%%", sysPct))
        setRow("idle",   String(format: "    Idle:   %.1f%%", max(0, 100 - cpuPct)))
        setRow("temp",   tempC.map { String(format: "Temp: %.1f°C", $0) } ?? "Temp: --", emphasized: true)

        if let m = mem {
            setRow("mem", "Memory: \(gb(m.used)) / \(gb(m.total))" +
                          String(format: " (%.1f%%)", memPct), emphasized: true)
            setRow("app",   "    App:        \(gb(m.app))")
            setRow("wired", "    Wired:      \(gb(m.wired))")
            setRow("comp",  "    Compressed: \(gb(m.compressed))")
            setRow("free",  "    Free:       \(gb(m.free))")
        }

        setRow("net",  "Network:", emphasized: true)
        setRow("up",   "    ↑ Upload:   \(netSpeedLong(upSpeed))")
        setRow("down", "    ↓ Download: \(netSpeedLong(downSpeed))")

        // ── Status-bar button: 两行，绘制成图片以精确控制垂直位置 ────────────────
        //   上行: CPU% + ↑上传速度
        //   下行: 温度 + ↓下载速度
        let tempStr = tempC.map { String(format: "%.0f°C", $0) } ?? "--"
        let cpuStr  = String(format: "%.0f%%", cpuPct)
        // 左列统一宽度后再加固定右间距，上下行箭头纵向对齐
        let leftWidth = max(cpuStr.count, tempStr.count)
        let cpuPad  = cpuStr  + String(repeating: " ", count: leftWidth - cpuStr.count) + "  "
        let tempPad = tempStr + String(repeating: " ", count: leftWidth - tempStr.count) + "  "
        let line1 = cpuPad  + "↑" + netSpeedShort(upSpeed)
        let line2 = tempPad + "↓" + netSpeedShort(downSpeed)

        let alert = cpuPct >= 85 || (tempC ?? 0) >= 95
        // 常规：模板色(系统按菜单栏背景自动渲染黑/白)；告警：亮黄色
        statusItem.button?.image = AppDelegate.makeStatusImage(line1: line1, line2: line2, alert: alert)
        statusItem.button?.imagePosition = .imageOnly
        statusItem.button?.title = ""
    }

    /// 手绘状态栏文字。常规用模板图(系统按菜单栏明暗自动渲染黑/白)，
    /// 告警用亮黄色(非模板)。flipped(左上原点) 绘制回调坐标系直观、文字不镜像。
    static func makeStatusImage(line1: String, line2: String, alert: Bool, verticalNudge: CGFloat = -1.0) -> NSImage {
        let barH = NSStatusBar.system.thickness
        let font = NSFont.monospacedDigitSystemFont(ofSize: 10.5, weight: .semibold)
        let lineHeight = (barH / 2).rounded(.up)

        let attrs: [NSAttributedString.Key: Any] = [.font: font]
        let w1 = (line1 as NSString).size(withAttributes: attrs).width
        let w2 = (line2 as NSString).size(withAttributes: attrs).width
        let hPad: CGFloat = 2
        let width = max(w1, w2) + hPad * 2
        let totalTextH = lineHeight * 2
        // 左上原点: 两行整体在 barH 中居中，再叠加 nudge
        let top = ((barH - totalTextH) / 2).rounded(.down) + verticalNudge

        // 模板图须用不透明黑色绘制，isTemplate 才会让系统整体重着色为黑/白；
        // 告警时用固定亮黄色并关闭模板，颜色才会真实显示。
        let drawColor: NSColor = alert
            ? NSColor(srgbRed: 1.0, green: 0.84, blue: 0.0, alpha: 1.0)
            : .black
        let drawAttrs: [NSAttributedString.Key: Any] = [.font: font, .foregroundColor: drawColor]

        let image = NSImage(size: NSSize(width: width, height: barH), flipped: true) { _ in
            (line1 as NSString).draw(at: NSPoint(x: hPad, y: top), withAttributes: drawAttrs)
            (line2 as NSString).draw(at: NSPoint(x: hPad, y: top + lineHeight), withAttributes: drawAttrs)
            return true
        }
        image.isTemplate = !alert
        return image
    }
}

// MARK: - Entry point

let app      = NSApplication.shared
app.setActivationPolicy(.accessory)
let delegate = AppDelegate()
app.delegate = delegate
app.run()
