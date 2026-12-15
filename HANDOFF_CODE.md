# HANDOFF — nRF52832 多节点 IN100 BLE 抓包/中继程序（代码修改会话交接）

## 1. Goal

基于 `D:\nrf\blinky`（nRF Connect SDK v3.4.2）为**沃态科技 nRF52832 核心开发板 V4.0** 持续开发通用**多节点 IN100 BLE 广播抓包/中继程序**：通过官方板卡 `nrf52dk/nrf52832` + `.overlay` 适配硬件，使用 BLE Observer 被动连续扫描接收多颗 IN100 广播，按协议特征（非固定 MAC）过滤识别，解析设备名 / `ADVCNT` / `VCC`，并逐步演进到多节点去重、状态管理、串口中继协议帧与按键交互。

> **会话职责定位**：本会话是**代码执行会话**——用户会按步骤发出明确的改代码需求，直接修改工程源码与配置（无需刻意隐藏代码，但每次严格只改当前要求的那一步，不提前实现后续步骤）。

---

## 2. Current State

### Confirmed Working / Implemented
- **硬件适配 Overlay（`D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay`）**：
  - 将官方 `nrf52dk` 的 `uart0_default` / `uart0_sleep` 裁剪为仅使用 V4.0 核心板连接 CH340N 的 `P0.06`（TX）与 `P0.08`（RX），无硬件流控。已验证生效。
- **Kconfig 配置（`D:\nrf\blinky\prj.conf`）**：
  - 已配置 `CONFIG_GPIO=y`、`CONFIG_BT=y`、`CONFIG_BT_OBSERVER=y`、`CONFIG_LOG=y`、`CONFIG_LOG_BACKEND_SHOW_COLOR=n`（消除串口助手 ANSI 色码）、`CONFIG_MAIN_STACK_SIZE=2048`、`CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=2048`、`CONFIG_BT_RX_STACK_SIZE=2048`（从默认 1024 扩容，防止回调解析与 hexdump 爆栈）。
  - 日志模式为 `CONFIG_LOG_MODE_DEFERRED=y`（UART0 115200 8N1），且未开启浮点格式化（`CONFIG_CBPRINTF_FP_SUPPORT` 未启用）。
- **第 3 步 + 第 4-1 步 + 第 4-2 步均已写入 `D:\nrf\blinky\src\main.c`（181 行）**：
  - 板载 `led0`（`P0.17`，低电平点亮）在 `main()` 中完成 `gpio_is_ready_dt()` + `gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE)` 初始化。
  - 蓝牙协议栈通过 `bt_enable(NULL)` 同步启动；扫描参数为 `BT_LE_SCAN_TYPE_PASSIVE`、`BT_LE_SCAN_OPT_NONE`（必须关闭重复包过滤）、`BT_GAP_SCAN_FAST_INTERVAL_MIN`（30 ms）与 `BT_GAP_SCAN_FAST_WINDOW`（30 ms，100% 占空比）；主循环 `while (1)` 内调用 `k_sleep(K_SECONDS(10))`。
  - **双层通用过滤 + TLV 载荷解析（`in100_ad_parse_cb` + `scan_recv_cb`）**：
    - 第 1 层：`type == BT_GAP_ADV_TYPE_ADV_NONCONN_IND`（`0x03`）；
    - 使用 `net_buf_simple_save()` → `bt_data_parse()` → `net_buf_simple_restore()` 保存/恢复原始广播缓冲区，确保 `LOG_HEXDUMP_INF` 打印完整原始载荷；
    - 第 2 层 + 解析：校验 `BT_DATA_MANUFACTURER_DATA`（`0xFF`）长度恰好 `5` 字节且前 2 字节小端 Company ID 为 `0x0505`（`sys_get_le16`），按大端序 `sys_get_be16` 提取偏移 `2..3` 的 `ADVCNT`，提取偏移 `4` 的 `vcc_raw` 并用纯整数 `((uint32_t)vcc_raw * 3125U) / 100U` 换算毫伏值；同时提取可选的 `BT_DATA_NAME_COMPLETE`（`0x09`）设备名（不依赖字段顺序，两者均找到后才提前返回 `false`）；
    - 无设备名时把 `"N/A"` 拷贝进栈上非 `const` 的 `parsed.name` 数组（避免延迟日志把 `const char *` 与栈指针混用引发悬空指针）；
    - 命中后打印 `IN100 Addr / Name / RSSI / ADVCNT / VCC`、`LOG_HEXDUMP_INF(ad->data, ad->len, "Raw AD")`，并翻转 `led0`。

### Currently Pending (Next Steps)
- **待板级验证（如尚未烧录验证第 4-2 步）**：增量 Build → Flash，核对 `ADVCNT` 与 `VCC` 打印值是否与 `Raw AD` 末尾 3 字节一致。
- **第 5 步（多节点状态管理与三信道去重）**：按「节点 MAC + 最近一次 `ADVCNT`」维护小型多节点记录表，滤除 IN100 在 37/38/39 三个广播信道瞬间发送的 1~3 包重复广播，可选统计丢包/在线状态。
- **第 6 步（中继输出协议与硬件交互）**：设计串口轻量输出帧供上位机/网关解析，并接入板载按键 `sw0`（`P0.13`）实现统计打印或模式切换。

---

## 3. Files in Play

| File Path | Role / Status |
| :--- | :--- |
| `D:\nrf\blinky\src\main.c` | 主程序（181 行）；已完成第 4-2 步，待后续按用户指令推进第 5/6 步 |
| `D:\nrf\blinky\prj.conf` | Kconfig 配置（8 行）；已扩容 BT RX 栈到 2048 并关闭 ANSI 日志颜色 |
| `D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay` | V4.0 核心板 UART0 引脚覆盖（`TX=P0.06`, `RX=P0.08`，无流控） |
| `D:\nrf\blinky\CMakeLists.txt` | 构建脚本（当前仅编译 `src/main.c`；拆模块时需同步添加 `.c` 文件） |
| `D:\desktop\项目文件\蓝牙\nrf52832核心开发板V4资料\` | 配套资料工作区（原理图、specs、设备树参考、NCS 示例） |
| `D:\desktop\项目文件\蓝牙\NanoBeaconConfigToolMpTool_261030\IN100Tools\logs\nano_beacon_config.cfg` | IN100 节点配置（20 s 广播间隔、-20 dBm 功率、13 字节明文载荷） |

---

## 4. Key Technical Decisions & Pitfalls Avoided

1. **官方板卡 + `.overlay` 适配**：使用 `nrf52dk/nrf52832` + `boards/nrf52dk_nrf52832.overlay`，未导入厂家板卡 `nrf52832core_wtkj`。
2. **协议特征过滤，MAC 作节点 ID**：不硬编码固定 MAC 白名单，保持 `BT_LE_SCAN_OPT_NONE` 关闭底层重复过滤，把去重留到应用层按 `MAC + ADVCNT` 实现。
3. **延迟日志字符串拷贝陷阱**：`CONFIG_LOG_MODE_DEFERRED=y` 下传栈上字符串给 `LOG_INF("%s", ...)` 必须保证实参类型为非 `const` 的 `char *`（如 `parsed.name`），不要用 `cond ? parsed.name : "N/A"` 退化为 `const char *`。
4. **纯整数电压计算**：未开启 `CONFIG_CBPRINTF_FP_SUPPORT`，`VCC` 必须用 `((uint32_t)vcc_raw * 3125U) / 100U` 计算毫伏再拆 `%u.%03u V`。
5. **不依赖 TLV 顺序**：`in100_ad_parse_cb()` 在同时拿到厂商段与设备名后才返回 `false`，防止字段顺序变化漏读设备名。
6. **缓冲区保存/恢复**：`bt_data_parse()` 会消耗 `net_buf_simple`，必须配合 `net_buf_simple_save()` / `net_buf_simple_restore()` 才能在之后打印完整原始字节。

---

## 5. Key Constraints (CRITICAL — 必须严格遵守)

1. **严格代码风格规范**：
   - **函数头注释**：统一使用 Doxygen 块注释格式（`/** @brief ... @param[in/out] ... @return ... */`）。
   - **行内 `/* ... */` 注释**：**必须写在代码右侧，严格从第 80 列开始**（1-based column 80，前面恰好 79 个半角字符，全部用空格对齐，禁用 Tab）。每次编辑完成后用脚本校验所有 `/* ` 均在第 80 列且无 Tab。
   - **大括号与缩进**：Allman 换行大括号风格，4 空格缩进，无 Tab，具名宏代替魔数。
   - **嵌入式安全**：遵守 `guan-embedded-c-style` 规范，显式长度校验、固定宽度整型、`static` 限定文件私有符号。
2. **按步精准修改**：每次仅实现用户当前要求的步骤，不擅自提前编写后续步骤的代码；修改前核实 NCS v3.4.2（`C:\ncs\v3.4.2\zephyr\include\...`）实际 API 与宏定义。
3. **构建与硬件环境**：
   - SDK：NCS v3.4.2（`C:\ncs\v3.4.2`），板卡目标：`nrf52dk/nrf52832`。
   - 修改 `prj.conf` 或 `.overlay` 后需提醒用户执行 **Pristine Build**；仅改 `.c`/`.h` 执行普通 **Build → Flash** 即可。
   - 硬件引脚：`LED0 = P0.17`（低电平亮）、`SW2/sw0 = P0.13`（低电平按下）、`UART0 TX = P0.06` / `RX = P0.08`（115200 8N1）。
