# HANDOFF — nRF52832 多节点 IN100 BLE 抓包/中继程序开发

## 1. Goal

从零开始，基于 `D:\nrf\blinky`（nRF Connect SDK v3.4.2）为**沃态科技 nRF52832 核心开发板 V4.0** 编写一个通用的 **多节点 IN100 BLE 广播抓包/中继程序**：通过官方板卡 `nrf52dk/nrf52832` + `.overlay` 适配硬件，使用标准 BLE Observer 被动扫描接收周围多颗 IN100 信标的广播包，通过**协议特征（而非固定 MAC 白名单）**过滤识别 IN100，解析其广播计数（`ADVCNT`）与供电电压（`VCC`），输出节点 MAC、RSSI 及解析结果，并用板载 `LED0` 做收包指示；后续进一步规划多节点去重与中继上报方案。

---

## 2. Current State

### Confirmed Working
- **硬件适配 Overlay 已生效**：`D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay` 已将 `uart0_default` 和 `uart0_sleep` 裁剪为仅使用 V4.0 核心板实际连接 CH340N 的 `P0.06`（TX）与 `P0.08`（RX），释放未接流控的 `P0.05`/`P0.07`；已在 `D:\nrf\blinky\build\blinky\zephyr\zephyr.dts`（628-654 行）合并验证生效。
- **基础 Kconfig 配置已生效**：`D:\nrf\blinky\prj.conf` 已启用 `CONFIG_GPIO=y`、`CONFIG_BT=y`、`CONFIG_BT_OBSERVER=y`、`CONFIG_LOG=y`、`CONFIG_MAIN_STACK_SIZE=2048`、`CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=2048`；日志后端默认走 `UART0` 异步延迟模式（`CONFIG_LOG_MODE_DEFERRED=y`、`CONFIG_LOG_BACKEND_UART=y`）。
- **第 3 步（全网 BLE 被动扫描最小闭环）已通过实测**：
  - `D:\nrf\blinky\src\main.c` 已实现 `scan_recv_cb()` + `bt_enable(NULL)` + `struct bt_le_scan_param`（`BT_LE_SCAN_TYPE_PASSIVE`、`BT_LE_SCAN_OPT_NONE`、`BT_GAP_SCAN_FAST_INTERVAL_MIN` / `BT_GAP_SCAN_FAST_WINDOW` 30 ms 100% 占空比）+ `bt_le_scan_start()` + `while (1) { k_sleep(K_SECONDS(10)); }`。
  - 编译零错误/零警告（Flash 14.99%、RAM 30.35%）。
  - 烧录到 V4.0 核心板后，通过 Type-C（CH340，115200 8N1）已正常刷出周围 BLE 设备的 MAC、RSSI 和载荷长度。

### Currently Pending (Next Task)
- **`prj.conf` 待补 2 项优化**：
  - `CONFIG_BT_RX_STACK_SIZE=2048`（当前 `.config` 默认为 `1024`，回调后续加解析与 hexdump 需扩容防栈溢出）
  - `CONFIG_LOG_BACKEND_SHOW_COLOR=n`（当前为 `y`，需关闭以消除 Windows 串口助手里的 `□[0m` ANSI 色码）
- **第 4 步待规划与分步实现（用户已确定过滤策略）**：
  - **采用第 1 层 + 第 2 层通用协议特征过滤**（不按固定 MAC 地址过滤，也暂不强制过滤设备名前缀）：
    1. **第 1 层**：广播包类型 `type == BT_GAP_ADV_TYPE_ADV_NONCONN_IND`（`0x03`）；
    2. **第 2 层**：广播载荷 TLV 中包含 `BT_DATA_MANUFACTURER_DATA`（`0xFF`），前 2 字节 Company ID 为 `0x0505`（InPlay 官方厂商 ID），且该段数据长度固定为 `5` 字节（2B `05 05` + 2B `ADVCNT` + 1B `VCC`）。
  - 命中后：打印节点 MAC（作为多节点身份 ID）、RSSI、原始 13 字节（需注意 `bt_data_parse()` 会消耗 `net_buf_simple`，可用 `net_buf_simple_save()` / `net_buf_simple_restore()` 保存恢复状态）、解析后的设备名 / `ADVCNT` / `VCC`，并翻转板载 `LED0`（`P0.17`）。
  - 需要继续规划第 4 步的分步实施路径，以及后续多节点场景的演进方案（如按 MAC+`ADVCNT` 针对 37/38/39 三信道去重、多节点缓存表/状态管理、中继转发格式等）。

---

## 3. Files in Play

| File Path | Role / Status |
| :--- | :--- |
| `D:\nrf\blinky\src\main.c` | 主程序；已完成第 3 步全网被动扫描闭环，待按第 4 步改造 |
| `D:\nrf\blinky\prj.conf` | Kconfig 配置；待补 `CONFIG_BT_RX_STACK_SIZE=2048` 和 `CONFIG_LOG_BACKEND_SHOW_COLOR=n` |
| `D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay` | V4.0 核心板 UART0 引脚差分覆盖文件；已验证生效 |
| `D:\nrf\blinky\CMakeLists.txt` | 工程构建脚本；当前仅包含 `src/main.c` |
| `D:\desktop\项目文件\蓝牙\NanoBeaconConfigToolMpTool_261030\IN100Tools\logs\nano_beacon_config.cfg` | 当前 IN100 配置文件（已确认与用户新上传文件一致） |
| `D:\desktop\项目文件\蓝牙\NanoBeaconConfigToolMpTool_261030\IN100Tools\logs\nano_beacon_packet.txt` | IN100 工具生成的实际空中包结构日志（用于核对字节序与载荷） |
| `D:\desktop\项目文件\蓝牙\nrf52832核心开发板V4资料\原理图\nrf52832核心开发板V4.0.png` | V4.0 开发板原理图（已核对所有关键引脚与时钟电路） |
| `D:\desktop\项目文件\蓝牙\nrf52832核心开发板V4资料\板卡设备树\my_boards.zip` | 厂家自定义板卡参考（仅作硬件核对参考，未导入） |

---

## 4. What Has Been Tried & Key Decisions (Why)

1. **未导入厂家自定义板卡 `nrf52832core_wtkj`**：用户明确希望掌握「官方通用板卡（`nrf52dk/nrf52832`）+ `.overlay` 差分适配」的通用方法，以便后续迁移其他芯片和自制板。
2. **放弃按固定 MAC 地址过滤 IN100**：用户指出实际中继场景下，一块蓝牙芯片会接收大量不同 MAC 的 IN100 节点，不可能硬编码每个节点的 MAC 白名单；MAC 应作为节点身份 ID 上报，过滤改用通用协议特征。
3. **暂不启用第 3 层设备名前缀（`"IN"`）过滤**：用户明确选择先只使用「第 1 层（不可连接广播 `0x03`）+ 第 2 层（`0xFF` 厂商 ID `0x0505` 且长度 = 5）」。
4. **必须关闭扫描去重（`BT_LE_SCAN_OPT_NONE`）**：官方例程默认开 `BT_LE_SCAN_OPT_FILTER_DUPLICATE`，但开启后底层会丢弃同一 MAC 后续更新了 `ADVCNT`/`VCC` 的新包，因此必须保持关闭，去重留在应用层按需处理。

---

## 5. Verified Protocol & Hardware Facts

### IN100 空中广播包规格（来自 `nano_beacon_config.cfg` 与 `nano_beacon_packet.txt`）
- **PHY / 信道 / 加密**：标准 BLE 1M PHY，标准 37/38/39 广播信道，`authEn = 0`（明文不加密），PDU 为 `ADV_NONCONN_IND`（`0x03`）。
- **测试时序与功率注意**：`interval = 20000`（**20 秒才发一次**），`txPower = -20`（**-20 dBm 极弱功率**，联调需将 IN100 与 nRF52832 放近至半米以内并等待 20~30 秒）；每次唤醒会在 37/38/39 三个信道各发一遍，同一 `ADVCNT` 可能瞬间收到 1~3 次。
- **13 字节广播载荷（AdvData）逐字节结构**：
  - AD1（6 字节）：`05 09 49 4E 30 32` → `Len=5`, `Type=0x09 (BT_DATA_NAME_COMPLETE)`, `Value="IN02"`
  - AD2（7 字节）：`06 FF 05 05 [HH LL] [VV]` → `Len=6`, `Type=0xFF (BT_DATA_MANUFACTURER_DATA)`:
    - 偏移 `0..1`：Company ID = `0x0505`（InPlay Inc.）
    - 偏移 `2..3`：`<ADVCNT 2byte 1 0>`，**大端序** 2 字节广播计数（`endian=1`，使用 `<zephyr/sys/byteorder.h>` 的 `sys_get_be16()` 读取）
    - 偏移 `4`：`<VCC 1byte 0 0>`，1 字节无符号整数，`vccUnit = 0.03125 V`（`31.25 mV/LSB`）；建议用纯整数 `vcc_mv = ((uint32_t)vcc_raw * 3125U) / 100U` 计算毫伏，拆分为 `%u.%03u V` 打印，避免依赖浮点格式化输出。

### V4.0 核心板硬件摘要（来自 `nrf52832核心开发板V4.0.png`）
- **MCU**：`NRF52832-QFAA-R`（512 KB Flash / 64 KB RAM），已焊外部 `32 MHz` + `32.768 kHz` 晶振与 `DCC` 电感电容（支持 DCDC）。
- **串口（CH340N）**：`P0.06`（NRF_TXD）接 CH340 RXD，`P0.08`（NRF_RXD）接 CH340 TXD，无 RTS/CTS，115200 8N1。
- **人机交互**：`LED0` = `P0.17`（低电平点亮，别名 `led0`）；`SW2`（按键 0）= `P0.13`（低电平按下，别名 `sw0`）；`SW1` = `P0.21`（RESET）；红色 `LED1` 为电源常亮灯。

---

## 6. Ordered Next Steps

1. **先向用户规划清晰的分步路线**（面向多节点 IN100 中继场景）：
   - 第 4-1 步：`prj.conf` 补两项优化 + `main.c` 实现第 1 层（`BT_GAP_ADV_TYPE_ADV_NONCONN_IND`）+ 第 2 层（`0xFF` + `0x0505` + 长度 5）过滤 + 用 `net_buf_simple_save()`/`restore()` 在解析后打印原始 13 字节 + `LED0` 收包闪烁，实测抓到真 IN100 包。
   - 第 4-2 步：在已有的 `bt_data_parse()` 回调里顺带提取设备名（若有）、大端 `ADVCNT` 和整数换算后的 `VCC`，对照原始字节验算。
   - 第 5 步（后续规划方向）：多节点去重（按 `MAC + ADVCNT` 维护小型节点表，滤除 37/38/39 三信道重复包并可统计丢包）、定义中继串口/协议帧输出格式，或用 `SW2` 按键做交互控制。
2. **确认方案后，严格一次只推进一小步**（从第 4-1 步开始），等用户自己写完并反馈代码或串口现象后，再 Review 并进入下一步。

---

## 7. Key Constraints (CRITICAL — 必须严格遵守)

1. **禁止直接给出完整代码或可复制粘贴的成品代码块**：用户明确要求「教我怎么写、为什么这么写，不要直接给我代码」。只能讲思路、API/宏/结构体名称、参数含义、注意事项和边界条件，由用户自己敲代码，之后你负责 Review。
2. **严格一步一步推进**：每次回复只推进当前一小步，不要一次性把后面好几步的详细实现全部堆出来。
3. **代码风格约定**（Review 用户代码时以此为准）：
   - 函数头采用 Doxygen 块注释（`/** @brief ... @param ... */`）；
   - 行内 `/* ... */` 注释统一从代码右侧第 80 列开始；
   - Allman 风格换行大括号，4 空格缩进。
4. **工具链与环境**：NCS v3.4.2（`C:\ncs\v3.4.2`），板卡目标 `nrf52dk/nrf52832`，修改 `prj.conf` 或 `.overlay` 后需通过 VS Code nRF Connect 的 `Pristine Build`（或 `Build` 确认 `.config` 更新）验证。
