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
            guard let v = readKey(k), v > 0, v < 1000 else { continue }  // 过滤 0/负值/SMC 脏数据
            let clamped = min(v, 199)                                    // 温度显示不超过 199°C
            if best == nil || clamped > best! { best = clamped }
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

// MARK: - Disk

struct DiskInfo {
    var total: Int64       // bytes
    var available: Int64   // bytes
}

/// 根卷容量与可用空间。可用空间用 important-usage 口径(含可清除空间)，
/// 与 Finder「可用性空间」一致；纯 volumeAvailableCapacityKey 会偏小而显得不一致。
func readDiskInfo() -> DiskInfo? {
    let url = URL(fileURLWithPath: "/")
    guard let v = try? url.resourceValues(forKeys: [
        .volumeTotalCapacityKey,
        .volumeAvailableCapacityForImportantUsageKey,
    ]) else { return nil }
    guard let total = v.volumeTotalCapacity, total > 0,
          let available = v.volumeAvailableCapacityForImportantUsage,
          available >= 0 else { return nil }
    return DiskInfo(total: Int64(total), available: available)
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

/// 磁盘用十进制单位(1 TB = 10^12 B)，与厂商标称容量和 Finder 口径一致；
/// 内存的 gb() 是二进制 GiB，两者不要混用。
func diskSize(_ bytes: Int64) -> String {
    let b = Double(bytes)
    if b >= 1e12 { return String(format: "%.2f TB", b / 1e12) }
    if b >= 1e9  { return String(format: "%.2f GB", b / 1e9) }
    if b >= 1e6  { return String(format: "%.2f MB", b / 1e6) }
    if b >= 1e3  { return String(format: "%.2f KB", b / 1e3) }
    return String(format: "%.0f B", b)
}

/// 按 1000 进制选档。阈值取 999.5 而非 1000: 否则 999.6 会被 "%.0f" 四舍五入成
/// "1000"，凭空多出 1 个字符、破坏状态栏定宽。
private func netSpeedParts(_ bps: Double) -> (value: Double, unit: String) {
    let v = max(0, bps)
    if v < 999.5  { return (v, "B") }
    let kb = v / 1e3
    if kb < 999.5 { return (kb, "K") }
    let mb = v / 1e6
    if mb < 999.5 { return (mb, "M") }
    let gb = v / 1e9
    if gb < 999.5 { return (gb, "G") }
    return (999, "G")
}

/// 数值 <10 时保留 1 位小数("8.6K")，否则取整("12K".."999K")。
/// 两者最长都是 4 字符("9.9K" == "999K")，所以状态栏列宽不受影响。
/// 判定用四舍五入后的值，避免 "9.95→10.0" 这类恰好越界写成 5 字符。
/// 恰好为 0 时不补小数，否则空闲网络会常年显示 "0.0B"。
private func netSpeedValue(_ x0: Double) -> String {
    let x1 = (x0 * 10).rounded() / 10
    if x1 < 0.05 { return "0" }                                  // "0B" / "0K"
    return x1 < 10 ? String(format: "%.1f", x1) : String(format: "%.0f", x0.rounded())
}

/// Long form for menu rows, e.g. "5 MB/s" / "8.6 MB/s". 数值最多 3 位。
func netSpeedLong(_ bps: Double) -> String {
    let p = netSpeedParts(bps)
    // 单位 B 直接是 "B/s"，其余拼成 "KB/s"/"MB/s"/"GB/s"
    let suffix = p.unit == "B" ? "B/s" : p.unit + "B/s"
    return netSpeedValue(p.value) + " " + suffix
}

/// Compact form for the status bar, e.g. "8.6K" / "999K". 恒为 ≤4 字符。
func netSpeedShort(_ bps: Double) -> String {
    let p = netSpeedParts(bps)
    return netSpeedValue(p.value) + p.unit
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
    var diskInfo: DiskInfo? = readDiskInfo()
    var diskAge = 0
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

        // Disk section (root volume)
        addRow("disk", title: "Disk:")
        for k in ["dstotal", "dsfree", "dsused"] { addRow(k) }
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

        // ── Disk (root volume; changes slowly, refresh every ~5s) ─────────────
        diskAge += 1
        if diskAge >= 5 {
            diskAge = 0
            if let d = readDiskInfo() { diskInfo = d }
        }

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

        if let d = diskInfo {
            let used = d.total - d.available
            let usedPct = d.total > 0 ? Double(used) / Double(d.total) * 100 : 0
            setRow("disk", "Disk: \(diskSize(d.available)) free of \(diskSize(d.total))",
                   emphasized: true)
            setRow("dsfree",  "    Available:  \(diskSize(d.available))")
            setRow("dstotal", "    Capacity:   \(diskSize(d.total))")
            setRow("dsused",  String(format: "    Used:       %@ (%.0f%%)",
                                     diskSize(used), usedPct))
        } else {
            setRow("disk", "Disk: --", emphasized: true)
        }

        // ── Status-bar button: 两行，绘制成图片以精确控制垂直位置 ────────────────
        //   上行: CPU%   + 上传速度
        //   下行: 温度   + 下载速度
        // (上下行即上传/下载，不再画 ↑↓ 箭头，省出菜单栏横向空间)
        // 每列宽度只取决于固定参考串(该列可能出现的最宽值)的实测宽度，
        // 与当前数值解耦 → 图片总宽恒定，左侧相邻图标不再被推着抖动。
        let tempStr = tempC.map { String(format: "%.0f°C", $0) } ?? "--"
        let cpuStr  = String(format: "%.0f%%", cpuPct)

        let alert = cpuPct >= 85 || (tempC ?? 0) >= 95
        // 常规：模板色(系统按菜单栏背景自动渲染黑/白)；告警：亮黄色
        statusItem.button?.image = AppDelegate.makeStatusImage(
            left1: cpuStr, right1: netSpeedShort(upSpeed),
            left2: tempStr, right2: netSpeedShort(downSpeed),
            alert: alert)
        statusItem.button?.imagePosition = .imageOnly
        statusItem.button?.title = ""
    }

    /// 手绘状态栏文字。常规用模板图(系统按菜单栏明暗自动渲染黑/白)，
    /// 告警用亮黄色(非模板)。flipped(左上原点) 绘制回调坐标系直观、文字不镜像。
    /// 布局: 左列右对齐 + 右列贴右缘，两列之间固定间距；
    /// 各列宽用固定参考串量出，总宽恒定；实测(而非按字符数估算)可避免
    /// 空格/标点 advance 不等宽带来的残余抖动。
    static func makeStatusImage(left1: String, right1: String,
                                left2: String, right2: String,
                                alert: Bool, verticalNudge: CGFloat = -1.0) -> NSImage {
        let barH = NSStatusBar.system.thickness
        let font = NSFont.monospacedDigitSystemFont(ofSize: 10.5, weight: .semibold)
        let lineHeight = (barH / 2).rounded(.up)
        let measureAttrs: [NSAttributedString.Key: Any] = [.font: font]
        func w(_ s: String) -> CGFloat { (s as NSString).size(withAttributes: measureAttrs).width }

        // 列宽 = 该列可能出现的"最宽参考串"的实测宽度，与实际显示值无关:
        //   左列: "100%" / "199°C"(温度已封顶 199，恒 ≤4 字符)；
        //   右列: 速度恒 ≤4 字符(<10 带 1 位小数，如 "9.9K" 与 "999K" 等长)，
        //         小数形态一并量一次，避免句点 advance 差异导致贴右缘溢出。
        let leftW  = max(w("100%"), w("199°C"))
        let rightW = max(w("999B"), w("999K"), w("999M"), w("999G"),
                         w("9.9B"), w("9.9K"), w("9.9M"), w("9.9G"))
        // 无箭头分隔，两列都是数字，靠稍大间距保持可读性
        let gap: CGFloat = 5
        let hPad: CGFloat = 2
        let width = hPad * 2 + leftW + gap + rightW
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
            func draw(_ s: String, _ y: CGFloat, rightEdge: CGFloat) {
                (s as NSString).draw(at: NSPoint(x: rightEdge - w(s), y: y), withAttributes: drawAttrs)
            }
            draw(left1,  top,              rightEdge: hPad + leftW)
            draw(right1, top,              rightEdge: width - hPad)
            draw(left2,  top + lineHeight, rightEdge: hPad + leftW)
            draw(right2, top + lineHeight, rightEdge: width - hPad)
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
