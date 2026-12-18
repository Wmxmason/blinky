# HANDOFF — nRF52832 多节点 IN100 BLE 抓包/中继程序（代码修改会话交接）

## 1. Goal

基于 `D:\nrf\blinky`（nRF Connect SDK v3.4.2）为**沃态科技 nRF52832 核心开发板 V4.0** 持续开发**多节点 IN100 BLE 广播抓包/中继程序**：通过官方板卡 `nrf52dk/nrf52832` + `.overlay` 适配硬件，使用 BLE Observer 被动连续扫描接收多颗烧录 `final.cfg` 固件的 IN100 节点广播，按固定 MAC 前缀（`C6:C5:C4:C3`）与 2 字节节点编号识别多节点，解析 `ADVCNT` / `VCC` / `ADC CH1` 并完成 64 节点状态管理与三信道去重。下一步将固件演进为**取消收包日志打印、经 UART0 直接输出解析后的结构化数据帧**（及后续可选 `sw0` 按键交互）。

> **会话职责与协作约定**：本交接面向**代码执行会话**。用户通常会逐条发出修改要求，且要求**先评估修改是否合适（指出边界风险或方案权衡），确认无问题后再落盘代码**；每次严格只改当前要求的那一步，以支持用户按步原子化提交 GitHub。

---

## 2. Current State

### Confirmed Working / Implemented（Git HEAD：`9dde314`，工作树干净）
最近提交链（`D:\nrf\blinky`）：
- `ee3bdac` 多节点状态管理与三信道去重
- `631aea4` 适配新广播数据帧长度
- `5267cd4` 宏定义与常量区微调
- `54bb89d` 更新核心结构体
- `30ad350` 新增 MAC 前缀校验与编号提取逻辑
- `833461f` TLV 解析回调
- `b11cced` 节点查表与去重记录
- `1204f51` 收包回调 scan_recv_cb 与头文件清理
- `99b65fe` 静态节点表容量改成64
- `9dde314` 删去收包时亮灭灯

已验证实现与构建结果：
- **硬件适配 Overlay（`D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay`）**：
  - `uart0_default` / `uart0_sleep` 裁剪为仅使用 V4.0 核心板连接 CH340N 的 `P0.06`（TX）与 `P0.08`（RX），无硬件流控（115200 8N1）。
- **Kconfig 配置（`D:\nrf\blinky\prj.conf`，8 行）**：
  - `CONFIG_GPIO=y`、`CONFIG_BT=y`、`CONFIG_BT_OBSERVER=y`、`CONFIG_LOG=y`、`CONFIG_LOG_BACKEND_SHOW_COLOR=n`、`CONFIG_MAIN_STACK_SIZE=2048`、`CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=2048`、`CONFIG_BT_RX_STACK_SIZE=2048`。
  - 当前仍处于默认 `CONFIG_LOG_MODE_DEFERRED=y` 日志模式，未启用 `CONFIG_CBPRINTF_FP_SUPPORT`。
- **主程序（`D:\nrf\blinky\src\main.c`，389 行，已全面适配 `final.cfg`）**：
  - **协议与 MAC 规则宏（L16–L35）**：
    - `0xFF` 厂商段载荷长度 `IN100_MFG_DATA_LEN = 6U`（`2B Company ID 0x0505 + 1B ADVCNT + 1B VCC + 2B ADC CH1`），已彻底移除旧版 `0x09` 设备名段及 `IN100_NAME_MAX_LEN`、`<zephyr/sys/util.h>`。
    - 字节偏移：`IN100_COMPANY_ID_OFFSET = 0U`、`IN100_ADVCNT_OFFSET = 2U`、`IN100_VCC_OFFSET = 3U`、`IN100_ADC_CH1_OFFSET = 4U`。
    - 纯整数换算：`VCC` 采用 `IN100_VCC_MV_X100 = 3125U`（`31.25 mV/LSB`）；`ADC CH1` 采用**方案 B（微伏级有符号定点数）** `IN100_ADC_UV_NUM = 3125`、`IN100_ADC_UV_DEN = 4`（精确对应 `0.78125 mV/LSB = 781.25 uV/LSB`，故意不加 `U` 后缀防止负补码无符号提升）。
    - MAC 寻址规则：`IN100_MAC_PREFIX_OFFSET = 2U`、`IN100_MAC_PREFIX_LEN = 4U`、`IN100_NODE_ID_OFFSET = 0U`，小端前缀数组 `in100_mac_prefix = { 0xC3U, 0xC4U, 0xC5U, 0xC6U }`（对应逻辑 MAC `C6:C5:C4:C3:HH:LL`，节点编号从 `0000` 起）。
    - 节点表容量：`IN100_MAX_NODES = 64U`；去重时间窗：`IN100_DUP_WINDOW_MS = 5000LL`（20 s 广播周期下 1B `ADVCNT` 回绕约 85.3 min）。
  - **数据结构（L40–L66）**：
    - `in100_adv_data_t`：`matched`、`uint8_t adv_cnt`、`uint8_t vcc_raw`、`uint32_t vcc_mv`、`int16_t adc_ch1_raw`、`int32_t adc_ch1_uv`。
    - `in100_node_t`：以 `uint16_t node_id` 为主键，记录 `in_use`、`node_id`、`last_adv_cnt`、`last_rssi`、`last_vcc_raw`、`last_vcc_mv`、`last_adc_ch1_raw`、`last_adc_ch1_uv`、`last_seen_ms`、`rx_count`、`dup_count`。
  - **三层过滤 + TLV 解析 + 去重流水线**：
    - `in100_mac_extract_node_id()`（L83–L104）：校验 `addr != NULL && node_id_out != NULL`、`addr->type == BT_ADDR_LE_RANDOM`、`addr->a.val[2..5]` 匹配 `in100_mac_prefix`，按 `sys_get_le16(&addr->a.val[0])` 提取 `uint16_t node_id`。
    - `in100_ad_parse_cb()`（L121–L145）：匹配 `BT_DATA_MANUFACTURER_DATA`（长度 `6U` 且小端 Company ID `0x0505`），读取 1B `adv_cnt`、1B `vcc_raw` 换算 `vcc_mv`、小端 2B 有符号补码 `adc_ch1_raw` 按有符号 `int32_t` 换算 `adc_ch1_uv`，命中后返回 `false` 立即停止遍历。
    - `in100_node_find_or_alloc()` / `in100_node_record()`（L158–L263）：按 `uint16_t node_id` 查表，空闲优先分配，表满按 `last_seen_ms` LRU 淘汰并打印 `ID 0x%04X`；同编号同 `ADVCNT` 且在 `5000 ms` 窗内静默去重并累加 `dup_count`。
    - `scan_recv_cb()`（L277–L343）：第 1 层 `BT_GAP_ADV_TYPE_ADV_NONCONN_IND` → 第 2 层 `in100_mac_extract_node_id()` → 第 3 层 `net_buf_simple_save`/`bt_data_parse`/`restore` → `in100_node_record()` → 当前仍用 `LOG_INF` + `LOG_HEXDUMP_INF` 打印，**已删除收包切灯**。
  - **LED0 保持静默常灭（L350–L361）**：`main()` 保留 `gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE)`，确保低电平点亮的 `LED0`（`P0.17`）上电即拉高熄灭，不浮空、不亮灯。
- **最新构建与风格校验**：
  - 增量编译 `cmake --build D:\nrf\blinky\build\blinky`：**0 error / 0 warning**；`FLASH = 79676 B`（15.20%），`RAM = 23472 B`（35.82%）。
  - 风格脚本校验：全文件 389 行无 Tab，所有行内 `/* ... */` 注释严格位于第 80 列。

### Currently Pending（待新会话推进）
- **核心待办（用户刚提出、待定协议细节）**：**改为不再打印日志，直接经 UART0 输出解析完的数据帧**。
  - 在动手改代码前，需先与用户对齐 3 项关键设计：
    1. **帧编码格式**：定长二进制帧（如 `0xAA 0x55` + 载荷 + CRC16） vs CSV 文本行帧 vs 带校验文本帧（如 `$IN100,...*XX\r\n`）。
    2. **帧内字段集合**：核心遥测（`node_id`, `adv_cnt`, `rssi`, `vcc_mv`, `adc_ch1_uv`） vs 附带原始码（`vcc_raw`, `adc_ch1_raw`） vs 附带网关时间戳/计数（`uptime_ms`, `rx_count`, `dup_count`）。
    3. **UART0 日志隔离与发送解耦架构**：是否修改 `prj.conf` 彻底关闭 UART0 上的 `CONFIG_LOG` / `CONFIG_CONSOLE` / `CONFIG_UART_CONSOLE` / `CONFIG_PRINTK`（若输出二进制帧则**必须**彻底关闭，否则 Zephyr/BT 启动日志会污染帧流）；以及是否引入 `k_msgq` 将 `scan_recv_cb`（BT RX 线程）与 `main()` 线程的 UART0 发送解耦（64 节点场景强烈推荐）。
- **后续可选待办**：接入板载按键 `sw0`（`P0.13`）交互；烧录上板实测验证。

---

## 3. Files in Play

| File Path | Role / Status |
| :--- | :--- |
| `D:\nrf\blinky\src\main.c` | 主程序（389 行）；已适配 `final.cfg`、64 节点表、LED0 静默，待改造输出通道为纯数据帧 |
| `D:\nrf\blinky\prj.conf` | Kconfig 配置（8 行）；若关闭日志改由应用独占 UART0 需同步修改并执行 Pristine Build |
| `D:\nrf\blinky\boards\nrf52dk_nrf52832.overlay` | V4.0 核心板 UART0 引脚覆盖（`TX=P0.06`, `RX=P0.08`，无流控） |
| `D:\nrf\blinky\CMakeLists.txt` | 构建脚本（当前仅编译 `src/main.c`；若拆帧协议/UART 模块需同步加入 `.c` 文件） |
| `D:\desktop\项目文件\蓝牙\NanoBeaconConfigToolMpTool_261030\IN100Tools\logs\final.cfg` | 最新 IN100 节点配置（无 `0x09` 设备名，6B `0xFF` 载荷：Company ID + 1B ADVCNT + 1B VCC + 2B ADC CH1，`interval=20000 ms`，`addrType=static`） |
| `D:\desktop\项目文件\蓝牙\NanoBeaconConfigToolMpTool_261030\IN100Tools\NanoBeacon IN100 Config Tool User Guide EN.pdf` | IN100 官方手册（第 2.2.2.3 节确认 ADC 为 16 位二进制补码、`0.78125 mV/LSB`） |

---

## 4. Key Technical Decisions & Pitfalls Avoided

1. **ADC CH1 编码与定点数安全**：
   - `final.cfg` 中 `<ADC CH1 2byte 0 0>` 标志位为 `0`（小端），官方手册第 36–37 页确认 ADC 为 **16 位二进制补码（`int16_t`）**、默认 `0.78125 mV/LSB`。
   - 换算宏 `IN100_ADC_UV_NUM = 3125`、`IN100_ADC_UV_DEN = 4` **严禁加 `U` 后缀**（否则 C 隐式类型提升会破坏负补码）；且不可用 `78125 / 100000`（`32767 * 78125 > INT32_MAX` 会溢出）。
   - 若将 `int16_t adc_ch1_raw` 按十六进制 `%04X` 格式化，必须先强转 `(uint16_t)` 再转 `(unsigned int)`，避免负数符号扩展为 `0xFFFFxxxx`。
2. **Zephyr MAC 字节序已核对源码**：
   - `C:\ncs\v3.4.2\zephyr\include\zephyr\bluetooth\addr.h` 的 `bt_addr_to_str()` 按 `val[5]..val[0]` 输出，因此逻辑地址 `C6:C5:C4:C3:HH:LL` 在 `addr->a.val[]` 中为 `val[2..5] = {0xC3, 0xC4, 0xC5, 0xC6}`、`val[0..1]` 为小端 `uint16_t node_id`。
3. **LED0 常灭保护**：
   - `LED0`（`P0.17`）低电平有效；已移除收包翻转，但刻意保留 `main()` 中的 `GPIO_OUTPUT_INACTIVE` 配置，防止引脚浮空微亮或额外耗电。
4. **64 节点与串口输出解耦建议**：
   - 当前 `main()` 在 `while (1)` 里空睡 `k_sleep(K_SECONDS(10))`。改为直接发串口数据帧后，建议在 `scan_recv_cb` 中将解析结果入队 `k_msgq`（`K_NO_WAIT`），由 `main()` 线程阻塞等待 `k_msgq_get(..., K_FOREVER)` 后通过 `uart0` 输出，既不阻塞 BT RX 线程、又不增加轮询功耗。
5. **Windows 跨盘构建注意事项**：
   - `west build` 在 `D:\nrf\blinky` 容易触发 Windows 跨盘 `relpath` 错误；仅修改 `.c`/`.h` 时可直接加载 `C:\ncs\toolchains\5f5ef0cea0\environment.json` 中的 `PATH`/`PYTHONPATH`/`ZEPHYR_*` 环境变量，调用 `C:\ncs\toolchains\5f5ef0cea0\opt\bin\cmake.exe --build D:\nrf\blinky\build\blinky` 做快速增量编译验证。
   - 一旦修改 `prj.conf` 或 `.overlay`，需提醒用户在 VS Code nRF Connect 中执行 **Pristine Build**。

---

## 5. Ordered Next Steps

1. **对齐数据帧协议与串口配置**（动手前先确认）：
   - 与用户确认数据帧格式（二进制帧 vs CSV/文本帧）、帧字段清单、校验方式（CRC16/XOR/无），以及是否彻底关闭 `prj.conf` 的 `LOG`/`CONSOLE` 并引入 `k_msgq` 解耦。
2. **按用户确认的粒度原子化修改**：
   - 若关闭日志并由应用独占 `uart0`：核对 NCS v3.4.2 `<zephyr/drivers/uart.h>` API（`DEVICE_DT_GET(DT_CHOSEN(zephyr_console))` 或 `DT_NODELABEL(uart0)`、`device_is_ready()`、`uart_poll_out()` 等）及 `prj.conf` 最小配置项（注意保留 `CONFIG_SERIAL=y`）。
   - 若引入 `k_msgq`：定义紧凑帧数据结构与 `K_MSGQ_DEFINE`，在 `scan_recv_cb()` 中 `k_msgq_put(..., K_NO_WAIT)`，在 `main()` 循环中 `k_msgq_get(..., K_FOREVER)` 组装并发送数据帧。
   - 移除 `scan_recv_cb()` 中的 `LOG_INF` / `LOG_HEXDUMP_INF`（以及视 `CONFIG_LOG` 开关决定是否移除 `LOG_MODULE_REGISTER` 与错误日志）。
3. **每次修改后严格校验**：
   - 运行 Python 脚本确认无 Tab 且全文件行内 `/* ... */` 注释严格位于第 80 列；
   - 执行增量编译（仅改 `.c`/`.h`）或提醒用户执行 **Pristine Build → Flash**（改动了 `prj.conf`）。

---

## 6. Key Constraints (CRITICAL — 必须严格遵守)

1. **先评估、再修改、按步原子提交**：
   - 对用户提出的每条修改要求，先结合协议细节与 NCS v3.4.2 头文件评估合理性与风险；无问题再修改，有分歧或编译风险先让用户拍板。
   - 严格只改当前要求的那一步，不提前实现后续步骤。
2. **严格代码风格规范（`guan-embedded-c-style`）**：
   - **函数头注释**：统一 Doxygen 块注释（`/** @brief ... @param[in/out] ... @return ... */`）。
   - **行内 `/* ... */` 注释**：**必须写在代码右侧，严格从第 80 列开始**（1-based column 80，左侧恰好 79 个半角字符，全空格对齐，禁用 Tab）。每次编辑完成后务必用脚本校验所有行内 `/*` 均在第 80 列且全文件无 Tab。
   - **大括号与缩进**：Allman 换行大括号（结构体/数组初始化器沿用文件内 `= {` 风格），4 空格缩进，无 Tab，具名宏代替魔数，固定宽度整型，`static` 限定文件私有符号。
3. **构建与硬件环境**：
   - SDK：NCS v3.4.2（`C:\ncs\v3.4.2`），Toolchain：`C:\ncs\toolchains\5f5ef0cea0`，板卡目标：`nrf52dk/nrf52832`。
   - 修改 `prj.conf` 或 `.overlay` 后必须提醒用户执行 **Pristine Build**；仅改 `.c`/`.h` 执行普通 **Build → Flash**。
   - 硬件引脚：`LED0 = P0.17`（低电平亮，已设为常灭）、`SW2/sw0 = P0.13`（低电平按下）、`UART0 TX = P0.06` / `RX = P0.08`（115200 8N1）。
