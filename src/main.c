#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>

#define IN100_COMPANY_ID        0x0505U                                        /* InPlay 厂商识别码 */
#define IN100_MFG_DATA_LEN      6U                                             /* 厂商段总长：2B ID + 1B ADVCNT + 1B VCC + 2B ADC */
#define IN100_COMPANY_ID_OFFSET 0U                                             /* 厂商 ID 在厂商段中的字节偏移 */
#define IN100_ADVCNT_OFFSET     2U                                             /* 广播计数 ADVCNT 字节偏移（1B） */
#define IN100_VCC_OFFSET        3U                                             /* 电压码 VCC 字节偏移（1B） */
#define IN100_ADC_CH1_OFFSET    4U                                             /* ADC CH1 采样值字节偏移（小端 2B 补码） */
#define IN100_VCC_MV_X100       3125U                                          /* 电压步进 31.25 mV/LSB 的 100 倍定点数 */
#define IN100_ADC_UV_NUM        3125                                           /* ADC CH1 步进 781.25 uV/LSB 有符号分数分子 */
#define IN100_ADC_UV_DEN        4                                              /* ADC CH1 步进 781.25 uV/LSB 有符号分数分母 */
#define IN100_MAC_PREFIX_OFFSET 2U                                             /* MAC 固定前缀在 addr->a.val 中的偏移 */
#define IN100_MAC_PREFIX_LEN    4U                                             /* MAC 固定前缀字节长度（C6:C5:C4:C3） */
#define IN100_NODE_ID_OFFSET    0U                                             /* 节点编号在 addr->a.val 中的偏移（小端 2B） */
#define IN100_MAX_NODES         64U                                            /* 多节点记录表最大容量 */
#define IN100_DUP_WINDOW_MS     5000LL                                         /* 同节点相同 ADVCNT 去重时间窗（ms） */
#define IN100_TX_MSGQ_DEPTH     64U                                            /* 待发中继温度帧消息队列深度 */
#define IN100_NTC_R5_01OHM      100000ULL                                      /* 下拉固定电阻 R5 = 10 kOhm（单位：0.1 Ohm） */
#define IN100_NTC_TEMP_MIN_X10  (-400)                                         /* NTC 阻温表下限温度（-40.0℃，单位 0.1℃） */
#define IN100_NTC_TEMP_MAX_X10  1400                                           /* NTC 阻温表上限温度（+140.0℃，单位 0.1℃） */
#define IN100_NTC_TEMP_STEP_X10 50                                             /* NTC 阻温表温度步进（5.0℃，单位 0.1℃） */
#define IN100_NTC_TABLE_LEN     37U                                            /* NTC 阻温表总点数（-40℃ ~ 140℃） */
#define IN100_TEMP_OFFSET_X10   0                                              /* 温度偏置微调量（单位 0.1℃，实测校准用） */
#define RELAY_UART_NODE         DT_NODELABEL(uart0)                            /* 连接中继的 UART0 设备树节点 */
#define RELAY_FRAME_HEADER_0    0xFFU                                          /* 板内串口协议帧头第 0 字节 */
#define RELAY_FRAME_HEADER_1_TX 0xFEU                                          /* 板内串口发送帧头第 1 字节 */
#define RELAY_FRAME_HEADER_1_RX 0x00U                                          /* 板内串口中继应答帧头第 1 字节 */
#define RELAY_FRAME_HEADER_2    0x00U                                          /* 板内串口协议帧头第 2 字节（串口参数） */
#define RELAY_CMD_TEMP_REPORT   0x64U                                          /* 板内传输温度命令字 */
#define RELAY_FUNC_TEMP_REPORT  0x7FU                                          /* 子站上报温度功能码 */
#define RELAY_TEMP_SIGN_MASK    0x8000U                                        /* 温度编码符号位掩码（1 表示负温） */
#define RELAY_TEMP_MAG_MAX      0x7FFFU                                        /* 温度编码绝对值上限（3276.7℃） */
#define RELAY_CRC16_INIT        0xFFFFU                                        /* CRC-16/MODBUS 初始值 */
#define RELAY_CRC16_POLY        0xA001U                                        /* CRC-16/MODBUS 反转多项式 */
#define RELAY_TX_FRAME_LEN      13U                                            /* 板内发送温度帧总长度（11B 载荷 + 2B CRC） */
#define RELAY_RX_ACK_LEN        8U                                             /* 中继应答帧总长度（6B 载荷 + 2B CRC） */
#define RELAY_RX_BYTE_Q_DEPTH   64U                                            /* 中继串口中断接收字节队列深度 */
#define RELAY_ACK_TIMEOUT_MS    500LL                                          /* 等待中继应答超时时间（ms，覆盖中继 200~300 ms 响应延迟） */
#define RELAY_TX_MAX_RETRIES    1U                                             /* 超时后最大重发次数（总计最多发 2 次） */
#define RELAY_FRAME_GAP_MS      20U                                            /* 帧间保护间隔（ms） */
#define RELAY_RSSI_LEVEL4_DBM   (-60)                                          /* BLE RSSI 信号等级 4 门槛（dBm） */
#define RELAY_RSSI_LEVEL3_DBM   (-70)                                          /* BLE RSSI 信号等级 3 门槛（dBm） */
#define RELAY_RSSI_LEVEL2_DBM   (-80)                                          /* BLE RSSI 信号等级 2 门槛（dBm） */
#define RELAY_RSSI_LEVEL1_DBM   (-90)                                          /* BLE RSSI 信号等级 1 门槛（dBm） */
#define LED0_NODE               DT_ALIAS(led0)                                 /* 板载 LED0 设备树节点（保持常灭） */

static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);    /* LED0 GPIO 描述符 */
static const struct device *const relay_uart = DEVICE_DT_GET(RELAY_UART_NODE); /* 连接中继的 UART0 设备指针 */
static const uint8_t in100_mac_prefix[IN100_MAC_PREFIX_LEN] = {                /* 小端 MAC 前缀（对应逻辑地址 C6:C5:C4:C3） */
    0xC3U, 0xC4U, 0xC5U, 0xC6U
};
static const uint32_t in100_ntc_rt_01ohm[IN100_NTC_TABLE_LEN] = {              /* 10K/B3950 NTC 阻温表（-40~140℃，单位 0.1 Ohm） */
    2772251U, 2115129U, 1572459U, 1166103U, 874288U,                           /* -40, -35, -30, -25, -20 ℃ */
    669248U,  518154U,  404505U,  317700U,  249350U,                           /* -15, -10,  -5,   0,   5 ℃ */
    196819U,  156212U,  124654U,  100000U,  80644U,                            /*  10,  15,  20,  25,  30 ℃ */
    65375U,   53271U,   43632U,   35920U,   29722U,                            /*  35,  40,  45,  50,  55 ℃ */
    24718U,   20659U,   17353U,   14648U,   12425U,                            /*  60,  65,  70,  75,  80 ℃ */
    10590U,   9083U,    7816U,    6744U,    5858U,                             /*  85,  90,  95, 100, 105 ℃ */
    5083U,    4412U,    3835U,    3341U,    2924U,                             /* 110, 115, 120, 125, 130 ℃ */
    2565U,    2258U                                                            /* 135, 140 ℃ */
};

/**
 * @brief IN100 广播载荷解析结果结构体
 */
typedef struct
{
    bool     matched;                                                          /* 是否命中 IN100 厂商特征 */
    uint8_t  adv_cnt;                                                          /* 广播计数器（1 字节循环计数） */
    uint8_t  vcc_raw;                                                          /* 原始供电电压码（31.25 mV/LSB） */
    uint32_t vcc_mv;                                                           /* 换算后的供电电压（单位：mV） */
    int16_t  adc_ch1_raw;                                                      /* ADC CH1 原始采样码（16 位有符号补码） */
    int32_t  adc_ch1_uv;                                                       /* 换算后的 ADC CH1 电压（单位：uV） */
} in100_adv_data_t;

/**
 * @brief 单个 IN100 节点的状态与去重记录结构体
 */
typedef struct
{
    bool     in_use;                                                           /* 表项是否已分配给活跃节点 */
    uint16_t node_id;                                                          /* 节点唯一编号（由 MAC 低 2 字节提取） */
    uint8_t  last_adv_cnt;                                                     /* 最近一次有效上报的广播计数 */
    int8_t   last_rssi;                                                        /* 最近一次有效上报的信号强度（dBm） */
    uint8_t  last_vcc_raw;                                                     /* 最近一次有效上报的原始电压码 */
    uint32_t last_vcc_mv;                                                      /* 最近一次有效上报的供电电压（mV） */
    int16_t  last_adc_ch1_raw;                                                 /* 最近一次有效上报的 ADC CH1 原始补码 */
    int32_t  last_adc_ch1_uv;                                                  /* 最近一次有效上报的 ADC CH1 电压（uV） */
    int64_t  last_seen_ms;                                                     /* 最近一次有效上报的系统时间戳（ms） */
    uint32_t rx_count;                                                         /* 累计有效上报次数（去重后） */
    uint32_t dup_count;                                                        /* 累计过滤的三信道重复包次数 */
} in100_node_t;

static in100_node_t in100_nodes[IN100_MAX_NODES];                              /* 多节点状态与去重记录表 */

/**
 * @brief 待经 UART0 转发给中继的单条解析消息结构体
 */
typedef struct
{
    uint16_t node_id;                                                          /* 节点子站号（从 0x0001 起） */
    int8_t   rssi;                                                             /* 本次 BLE 接收信号强度（dBm） */
    uint32_t vcc_mv;                                                           /* 节点供电电压（单位：mV，供温度换算预留） */
    int32_t  adc_ch1_uv;                                                       /* ADC CH1 采样电压（单位：uV，供温度换算） */
} in100_tx_msg_t;

K_MSGQ_DEFINE(in100_tx_msgq, sizeof(in100_tx_msg_t), IN100_TX_MSGQ_DEPTH, 4U); /* BT RX 到主线程的待发消息队列 */
K_MSGQ_DEFINE(relay_rx_byte_q, sizeof(uint8_t), RELAY_RX_BYTE_Q_DEPTH, 1U);    /* UART0 中断接收字节队列 */

static uint32_t relay_tx_drop_count;                                           /* 发送队列满导致的丢包计数 */
static uint32_t relay_temp_err_count;                                          /* NTC 开路/短路异常导致的丢包计数 */
static uint32_t relay_tx_ok_count;                                             /* 收到中继合法应答的发送成功计数 */
static uint32_t relay_tx_fail_count;                                           /* 重发耗尽仍无合法应答的失败计数 */
static uint16_t relay_last_id;                                                 /* 最近一次合法应答返回的中继编号 */

/**
 * @brief 计算板内串口协议 CRC-16/MODBUS 校验值
 *
 * 采用初值 0xFFFF、反转多项式 0xA001 逐字节迭代计算，返回值在帧尾按
 * 低字节在前、高字节在后的小端顺序发送。
 *
 * @param[in] data 待校验字节缓冲区指针
 * @param[in] len  待校验字节长度
 *
 * @return 16 位 CRC-16/MODBUS 校验值（入参为空时返回 0）
 */
static uint16_t relay_crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = RELAY_CRC16_INIT;
    size_t i;
    uint8_t bit;

    if (data == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (uint16_t)((crc >> 1U) ^ RELAY_CRC16_POLY);
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

/**
 * @brief 将 BLE 接收信号强度（RSSI）映射为 0~4 级信号等级
 *
 * @param[in] rssi 有符号 BLE RSSI（单位：dBm）
 *
 * @return 信号等级（0 最弱，4 最强）
 */
static uint8_t relay_rssi_to_level(int8_t rssi)
{
    if (rssi >= RELAY_RSSI_LEVEL4_DBM)
    {
        return 4U;
    }
    if (rssi >= RELAY_RSSI_LEVEL3_DBM)
    {
        return 3U;
    }
    if (rssi >= RELAY_RSSI_LEVEL2_DBM)
    {
        return 2U;
    }
    if (rssi >= RELAY_RSSI_LEVEL1_DBM)
    {
        return 1U;
    }

    return 0U;
}

/**
 * @brief 将有符号 0.1℃ 温度值编码为协议 16 位符号-幅值格式
 *
 * 协议规定最高位（Bit15）为符号位（0 表示正温，1 表示负温），
 * 低 15 位（Bit14..0）为温度绝对值乘以 10，并限幅至 0x7FFF。
 *
 * @param[in] temp_x10 有符号温度值（单位：0.1℃，如 250 表示 +25.0℃）
 *
 * @return 16 位符号-幅值编码值
 */
static uint16_t relay_encode_temp_x10(int16_t temp_x10)
{
    int32_t mag;
    uint16_t sign_bit = 0U;

    if (temp_x10 < 0)                                                          /* 负温置 Bit15 符号位并以 int32_t 取绝对值 */
    {
        sign_bit = RELAY_TEMP_SIGN_MASK;
        mag = -(int32_t)temp_x10;
    }
    else
    {
        mag = (int32_t)temp_x10;
    }

    if (mag > (int32_t)RELAY_TEMP_MAG_MAX)                                     /* 限幅保护，避免溢出污染符号位 */
    {
        mag = (int32_t)RELAY_TEMP_MAG_MAX;
    }

    return (uint16_t)(sign_bit | (uint16_t)mag);
}

/**
 * @brief 将 IN100 节点供电电压与 ADC CH1 电压换算为 0.1℃ 温度值
 *
 * 按硬件电路（VCC - NTC - ADC_CH1 - R5(10k) - MGPIO6(GND)）以比值法计算
 * NTC 阻值（单位 0.1 Ohm），再对 10K/B3950 降序阻温表执行二分查找与段内
 * 线性插值。若传感器开路/短路（adc_ch1_uv <= 0 或 adc_ch1_uv >= vcc_uv）
 * 则返回 false 由调用方丢弃；有效电压但超出 -40℃~140℃ 查表范围时限幅输出。
 *
 * @param[in]  vcc_mv       节点供电电压（单位：mV）
 * @param[in]  adc_ch1_uv   ADC CH1 采样电压（单位：uV）
 * @param[out] temp_x10_out 换算成功时输出有符号温度值（单位：0.1℃）
 *
 * @return true  电压有效且完成温度换算
 * @return false 参数无效或检测到 NTC 开路/短路故障
 */
static bool in100_adc_to_temp_x10(uint32_t vcc_mv,
                                  int32_t adc_ch1_uv,
                                  int16_t *temp_x10_out)
{
    int64_t vcc_uv;
    uint64_t r_ntc_01ohm;
    uint64_t r_hi;
    uint64_t r_lo;
    uint64_t span;
    uint64_t delta_r;
    size_t low = 0U;
    size_t high = IN100_NTC_TABLE_LEN - 1U;
    size_t mid;
    int32_t frac_x10;
    int32_t temp_x10;

    if (temp_x10_out == NULL)
    {
        return false;
    }

    vcc_uv = (int64_t)vcc_mv * 1000LL;                                         /* 统一换算为微伏与 adc_ch1_uv 同量纲计算 */
    if (vcc_uv <= 0LL || adc_ch1_uv <= 0 || (int64_t)adc_ch1_uv >= vcc_uv)     /* 拦截 VCC 无效或 NTC 开路/短路异常 */
    {
        return false;
    }

    r_ntc_01ohm = ((IN100_NTC_R5_01OHM * (uint64_t)(vcc_uv - (int64_t)adc_ch1_uv)) +
                   ((uint64_t)adc_ch1_uv / 2ULL)) / (uint64_t)adc_ch1_uv;      /* R_ntc = R5 * (VCC - Vadc) / Vadc（四舍五入） */

    if (r_ntc_01ohm >= (uint64_t)in100_ntc_rt_01ohm[0])                        /* 低于 -40.0℃ 边界限幅 */
    {
        *temp_x10_out = (int16_t)(IN100_NTC_TEMP_MIN_X10 + IN100_TEMP_OFFSET_X10);
        return true;
    }

    if (r_ntc_01ohm <= (uint64_t)in100_ntc_rt_01ohm[IN100_NTC_TABLE_LEN - 1U]) /* 高于 +140.0℃ 边界限幅 */
    {
        *temp_x10_out = (int16_t)(IN100_NTC_TEMP_MAX_X10 + IN100_TEMP_OFFSET_X10);
        return true;
    }

    while ((high - low) > 1U)                                                  /* 在降序阻温表中二分定位所在 5℃ 区间 */
    {
        mid = low + ((high - low) / 2U);
        if (r_ntc_01ohm > (uint64_t)in100_ntc_rt_01ohm[mid])
        {
            high = mid;
        }
        else
        {
            low = mid;
        }
    }

    r_hi = (uint64_t)in100_ntc_rt_01ohm[low];
    r_lo = (uint64_t)in100_ntc_rt_01ohm[low + 1U];
    span = r_hi - r_lo;
    delta_r = r_hi - r_ntc_01ohm;
    frac_x10 = (int32_t)(((delta_r * (uint64_t)IN100_NTC_TEMP_STEP_X10) +
                          (span / 2ULL)) / span);                              /* 段内线性插值并四舍五入至 0.1℃ */
    temp_x10 = (int32_t)IN100_NTC_TEMP_MIN_X10 +
               ((int32_t)low * (int32_t)IN100_NTC_TEMP_STEP_X10) +
               frac_x10 + (int32_t)IN100_TEMP_OFFSET_X10;

    *temp_x10_out = (int16_t)temp_x10;
    return true;
}

/**
 * @brief 组装 13 字节板内传输温度命令帧（命令字 0x64）
 *
 * 帧布局：FF FE 00 64 [子站号大端2B] 7F [温度编码大端2B] [RSSI 1B] [等级 1B] [CRC小端2B]。
 *
 * @param[in]  sub_id   16 位子站号（大端写入帧内）
 * @param[in]  temp_x10 有符号温度值（单位：0.1℃）
 * @param[in]  rssi     BLE 实测有符号 RSSI（单位：dBm）
 * @param[out] frame    输出 13 字节完整串口发送帧缓冲区
 */
static void relay_build_temp_frame(uint16_t sub_id,
                                   int16_t temp_x10,
                                   int8_t rssi,
                                   uint8_t frame[RELAY_TX_FRAME_LEN])
{
    uint16_t temp_encoded;
    uint16_t crc;

    temp_encoded = relay_encode_temp_x10(temp_x10);

    frame[0] = RELAY_FRAME_HEADER_0;                                           /* 固定帧头 0xFF */
    frame[1] = RELAY_FRAME_HEADER_1_TX;                                        /* 固定帧头 0xFE */
    frame[2] = RELAY_FRAME_HEADER_2;                                           /* 串口设置参数类型 0x00 */
    frame[3] = RELAY_CMD_TEMP_REPORT;                                          /* 板内传输温度命令 0x64 */
    sys_put_be16(sub_id, &frame[4]);                                           /* 子站号（高字节在前） */
    frame[6] = RELAY_FUNC_TEMP_REPORT;                                         /* 功能码 0x7F（子站上报温度） */
    sys_put_be16(temp_encoded, &frame[7]);                                     /* 温度编码（高字节在前） */
    frame[9] = (uint8_t)rssi;                                                  /* BLE 实测有符号 RSSI 原始字节 */
    frame[10] = relay_rssi_to_level(rssi);                                     /* 按 BLE RSSI 分档的信号等级（0~4） */

    crc = relay_crc16_modbus(frame, RELAY_TX_FRAME_LEN - 2U);                  /* 计算前 11 字节 CRC-16/MODBUS */
    sys_put_le16(crc, &frame[11]);                                             /* CRC 低字节在前、高字节在后 */
}

/**
 * @brief UART0 中断接收回调（搬运中继回复字节至队列）
 *
 * 在中断上下文中将 UART0 RX FIFO 内所有可读字节快速转存至 relay_rx_byte_q，
 * 协议帧同步与 CRC 校验由主线程完成，避免在中断中做耗时处理。
 *
 * @param[in] dev       触发中断的 UART 设备实例指针
 * @param[in] user_data 用户上下文指针（未使用）
 */
static void relay_uart_isr_cb(const struct device *dev, void *user_data)
{
    uint8_t rx_buf[16];
    int rx_len;
    int i;

    ARG_UNUSED(user_data);

    if (!uart_irq_update(dev))
    {
        return;
    }

    while (uart_irq_rx_ready(dev) > 0)                                         /* 排空当前 RX FIFO 中全部可用字节 */
    {
        rx_len = uart_fifo_read(dev, rx_buf, (int)sizeof(rx_buf));
        if (rx_len <= 0)
        {
            break;
        }

        for (i = 0; i < rx_len; i++)
        {
            (void)k_msgq_put(&relay_rx_byte_q, &rx_buf[i], K_NO_WAIT);         /* 队列满时静默丢弃，禁止在 ISR 中阻塞 */
        }
    }
}

/**
 * @brief 在超时窗口内滑动接收并校验中继 8 字节 0x64 应答帧
 *
 * 期望应答帧格式：FF 00 00 64 [中继ID大端2B] [CRC-16/MODBUS小端2B]。
 * 采用 8 字节滑动窗口吸收前导噪声字节，校验帧头与 CRC 全部通过后返回。
 *
 * @param[in]  timeout_ms   最长等待超时时间（单位：ms）
 * @param[out] relay_id_out 可选输出参数，校验通过时写入 16 位中继编号
 *
 * @return true  在超时前收到合法 0x64 应答帧
 * @return false 等待超时仍未收到合法应答帧
 */
static bool relay_wait_ack(int64_t timeout_ms, uint16_t *relay_id_out)
{
    uint8_t window[RELAY_RX_ACK_LEN];
    size_t count = 0U;
    int64_t deadline_ms;
    int64_t rem_ms;
    uint8_t byte;
    uint16_t crc_calc;
    uint16_t crc_rx;

    deadline_ms = k_uptime_get() + timeout_ms;

    while (true)
    {
        rem_ms = deadline_ms - k_uptime_get();
        if (rem_ms <= 0LL)
        {
            return false;
        }

        if (k_msgq_get(&relay_rx_byte_q, &byte, K_MSEC((int32_t)rem_ms)) != 0)
        {
            return false;
        }

        if (count < RELAY_RX_ACK_LEN)                                          /* 未满 8 字节时直接追加 */
        {
            window[count++] = byte;
        }
        else                                                                   /* 已满 8 字节时左移 1 字节滑动匹配 */
        {
            memmove(&window[0], &window[1], RELAY_RX_ACK_LEN - 1U);
            window[RELAY_RX_ACK_LEN - 1U] = byte;
        }

        if (count == RELAY_RX_ACK_LEN &&
            window[0] == RELAY_FRAME_HEADER_0 &&
            window[1] == RELAY_FRAME_HEADER_1_RX &&
            window[2] == RELAY_FRAME_HEADER_2 &&
            window[3] == RELAY_CMD_TEMP_REPORT)
        {
            crc_calc = relay_crc16_modbus(window, RELAY_RX_ACK_LEN - 2U);
            crc_rx = sys_get_le16(&window[6]);
            if (crc_calc == crc_rx)                                            /* 帧头与 CRC 均通过：确认收到中继应答 */
            {
                if (relay_id_out != NULL)
                {
                    *relay_id_out = sys_get_be16(&window[4]);
                }
                return true;
            }
        }
    }
}

/**
 * @brief 经 UART0 发送 13 字节温度帧并等待中继应答（支持超时重发）
 *
 * 每次发送前清空残留接收字节，阻塞发出 13 字节后等待中继回复；
 * 若在 RELAY_ACK_TIMEOUT_MS 内未收到合法应答，则按配置最多重发 RELAY_TX_MAX_RETRIES 次。
 *
 * @param[in]  frame        待发送的 13 字节完整帧缓冲区
 * @param[out] relay_id_out 可选输出参数，应答成功时写入中继编号
 *
 * @return true  中继应答校验通过
 * @return false 所有重发尝试均超时或未通过校验
 */
static bool relay_send_frame_with_ack(const uint8_t frame[RELAY_TX_FRAME_LEN],
                                      uint16_t *relay_id_out)
{
    uint8_t attempt;
    size_t i;

    for (attempt = 0U; attempt <= RELAY_TX_MAX_RETRIES; attempt++)
    {
        k_msgq_purge(&relay_rx_byte_q);                                        /* 发帧前清除残留脏字节，避免错配旧应答 */

        for (i = 0U; i < RELAY_TX_FRAME_LEN; i++)
        {
            uart_poll_out(relay_uart, frame[i]);                               /* 逐字节输出至 UART0（9600 8N1） */
        }

        if (relay_wait_ack(RELAY_ACK_TIMEOUT_MS, relay_id_out))                /* 在 500 ms 超时窗口内等待并校验应答 */
        {
            return true;
        }

        if (attempt < RELAY_TX_MAX_RETRIES)                                    /* 准备重发前保留短保护间隔 */
        {
            k_msleep(RELAY_FRAME_GAP_MS);
        }
    }

    return false;
}

/**
 * @brief 校验 IN100 节点 MAC 前缀并提取 2 字节节点编号
 *
 * 检查地址指针与输出指针有效性、地址类型是否为静态随机地址（BT_ADDR_LE_RANDOM），
 * 以及小端存储的 addr->a.val[2..5] 是否匹配固定前缀 C6:C5:C4:C3；
 * 全部通过后按小端序提取 addr->a.val[0..1] 作为唯一节点编号。
 *
 * @param[in]  addr        发送方 BLE MAC 地址指针
 * @param[out] node_id_out 校验通过时输出 16 位节点编号
 *
 * @return true  MAC 符合本系统节点规则，已输出节点编号
 * @return false 参数无效、地址类型不符或前缀不匹配
 */
static bool in100_mac_extract_node_id(const bt_addr_le_t *addr,
                                      uint16_t *node_id_out)
{
    if (addr == NULL || node_id_out == NULL)
    {
        return false;
    }

    if (addr->type != BT_ADDR_LE_RANDOM)                                       /* 仅接受静态随机地址（对应 final.cfg static） */
    {
        return false;
    }

    if (memcmp(&addr->a.val[IN100_MAC_PREFIX_OFFSET],
               in100_mac_prefix,
               IN100_MAC_PREFIX_LEN) != 0)                                     /* 比对固定前缀 C6:C5:C4:C3 */
    {
        return false;
    }

    *node_id_out = sys_get_le16(&addr->a.val[IN100_NODE_ID_OFFSET]);           /* 提取小端 2 字节节点编号 */
    return true;
}

/**
 * @brief 广播 TLV 字段解析回调（载荷过滤与字段提取）
 *
 * 由 bt_data_parse() 逐段调用：校验厂商自定义数据段（0xFF）是否满足
 * 长度 6 字节且厂商 ID 为 0x0505；命中后提取 1 字节 ADVCNT、将 1 字节
 * VCC 按纯整数换算为毫伏值，并按小端序提取 2 字节有符号补码 ADC CH1
 * 后按有符号纯整数换算为微伏值。
 *
 * @param[in]  data      当前遍历到的广播 AD 字段结构体指针
 * @param[out] user_data 指向 in100_adv_data_t 解析结果结构体的指针
 *
 * @return false 已命中并提取完成，提前停止遍历
 * @return true  继续遍历后续 AD 字段
 */
static bool in100_ad_parse_cb(struct bt_data *data, void *user_data)
{
    in100_adv_data_t *parsed = (in100_adv_data_t *)user_data;

    switch (data->type)
    {
    case BT_DATA_MANUFACTURER_DATA:                                            /* 校验并解析厂商数据段（类型 0xFF） */
        if (data->data_len == IN100_MFG_DATA_LEN &&
            sys_get_le16(&data->data[IN100_COMPANY_ID_OFFSET]) == IN100_COMPANY_ID)
        {
            parsed->matched     = true;
            parsed->adv_cnt     = data->data[IN100_ADVCNT_OFFSET];             /* 提取 1 字节广播计数 */
            parsed->vcc_raw     = data->data[IN100_VCC_OFFSET];                /* 提取 1 字节原始电压码 */
            parsed->vcc_mv      = ((uint32_t)parsed->vcc_raw * IN100_VCC_MV_X100) / 100U;
            parsed->adc_ch1_raw = (int16_t)sys_get_le16(&data->data[IN100_ADC_CH1_OFFSET]);
            parsed->adc_ch1_uv  = ((int32_t)parsed->adc_ch1_raw * IN100_ADC_UV_NUM) / IN100_ADC_UV_DEN;
        }
        break;

    default:
        break;
    }

    return !parsed->matched;                                                   /* 命中目标厂商段后即刻停止遍历 */
}

/**
 * @brief 按节点编号查找节点槽位，未命中时分配空闲或最久未活跃槽位
 *
 * 在固定容量的静态节点表中线性检索目标节点编号；若未找到，优先返回首个空闲槽位；
 * 若表已满，则按 LRU 策略淘汰最近一次有效上报时间最早的节点槽位。
 *
 * @param[in]  node_id 目标节点 16 位唯一编号
 * @param[out] is_new  命中已有节点时置为 false，新分配或淘汰复用时置为 true
 *
 * @return 节点表槽位下标（0 ~ IN100_MAX_NODES - 1）
 */
static size_t in100_node_find_or_alloc(uint16_t node_id, bool *is_new)
{
    size_t free_idx = IN100_MAX_NODES;
    size_t oldest_idx = IN100_MAX_NODES;
    size_t i;

    for (i = 0U; i < IN100_MAX_NODES; i++)
    {
        if (in100_nodes[i].in_use)
        {
            if (in100_nodes[i].node_id == node_id)                             /* 命中已有节点，直接返回槽位 */
            {
                *is_new = false;
                return i;
            }

            if (oldest_idx == IN100_MAX_NODES ||
                in100_nodes[i].last_seen_ms < in100_nodes[oldest_idx].last_seen_ms)
            {
                oldest_idx = i;
            }
        }
        else if (free_idx == IN100_MAX_NODES)
        {
            free_idx = i;                                                      /* 记录首个空闲槽位下标 */
        }
    }

    *is_new = true;

    if (free_idx < IN100_MAX_NODES)
    {
        return free_idx;
    }

    return oldest_idx;                                                         /* 表满时淘汰最久未活跃节点 */
}

/**
 * @brief 更新多节点状态表并执行三信道重复包去重
 *
 * 以「节点编号 + 最近一次 ADVCNT」为主要依据，辅以去重时间窗防止节点复位
 * 后偶发相同 ADVCNT 被误丢弃。仅在判定为有效新上报时更新节点状态并放行。
 *
 * @param[in]  node_id  发送方节点 16 位唯一编号
 * @param[in]  rssi     本次接收信号强度（dBm）
 * @param[in]  parsed   已解析完成的 IN100 广播载荷结构体指针
 * @param[out] slot_out 可选输出参数，返回对应的节点表槽位下标（可为 NULL）
 *
 * @return true  本次为有效新上报，已更新节点状态
 * @return false 本次为同一次唤醒的三信道重复包，应静默过滤
 */
static bool in100_node_record(uint16_t node_id,
                              int8_t rssi,
                              const in100_adv_data_t *parsed,
                              size_t *slot_out)
{
    int64_t now_ms;
    bool is_new = false;
    size_t idx;
    in100_node_t *node;

    if (parsed == NULL)
    {
        return false;
    }

    now_ms = k_uptime_get();
    idx = in100_node_find_or_alloc(node_id, &is_new);
    node = &in100_nodes[idx];

    if (slot_out != NULL)
    {
        *slot_out = idx;
    }

    if (!is_new &&
        parsed->adv_cnt == node->last_adv_cnt &&
        (now_ms - node->last_seen_ms) < IN100_DUP_WINDOW_MS)                   /* 同节点相同 ADVCNT 且在时间窗内：过滤重复 */
    {
        node->dup_count++;
        return false;
    }

    if (is_new)                                                                /* 新节点或复用淘汰槽位：重置表项并绑定编号 */
    {
        memset(node, 0, sizeof(*node));
        node->in_use  = true;
        node->node_id = node_id;
    }

    node->last_adv_cnt     = parsed->adv_cnt;                                  /* 更新节点最新遥测状态 */
    node->last_rssi        = rssi;
    node->last_vcc_raw     = parsed->vcc_raw;
    node->last_vcc_mv      = parsed->vcc_mv;
    node->last_adc_ch1_raw = parsed->adc_ch1_raw;
    node->last_adc_ch1_uv  = parsed->adc_ch1_uv;
    node->last_seen_ms     = now_ms;
    node->rx_count++;

    return true;
}

/**
 * @brief 蓝牙广播收包回调函数
 *
 * 空中每收到一包 BLE 广播数据时，由蓝牙协议栈自动调用。
 * 依次执行广播类型过滤、MAC 固定前缀校验与编号提取、载荷 TLV 解析及
 * 多节点三信道去重，仅在确认有效新上报后更新多节点状态表并将待发消息
 * 非阻塞入队，由主线程完成串口组帧发送与应答校验。
 *
 * @param[in] addr 发送方 BLE MAC 地址指针
 * @param[in] rssi 接收信号强度指示（单位：dBm，通常为负值）
 * @param[in] type 广播包类型（如可连接/不可连接/扫描响应等）
 * @param[in] ad   承载广播载荷数据的缓冲区指针
 */
static void scan_recv_cb(const bt_addr_le_t *addr,
                         int8_t rssi,
                         uint8_t type,
                         struct net_buf_simple *ad)
{
    in100_adv_data_t parsed = { 0 };
    in100_tx_msg_t tx_msg;
    uint16_t node_id = 0U;

    if (type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND)                               /* 第 1 层过滤：仅保留不可连接广播 (0x03) */
    {
        return;
    }

    if (!in100_mac_extract_node_id(addr, &node_id))                            /* 第 2 层过滤：校验 MAC 前缀并提取编号 */
    {
        return;
    }

    if (node_id == 0U)                                                         /* 防御子站号 0（中继固件丢弃 0 号节点） */
    {
        return;
    }

    bt_data_parse(ad, in100_ad_parse_cb, &parsed);                             /* 第 3 层过滤并解析 ADVCNT、VCC 与 ADC1 */

    if (!parsed.matched)
    {
        return;
    }

    if (!in100_node_record(node_id, rssi, &parsed, NULL))                      /* 按编号 + ADVCNT 过滤三信道重复上报 */
    {
        return;
    }

    tx_msg.node_id    = node_id;                                               /* 封装待发消息，非阻塞入队给主线程处理 */
    tx_msg.rssi       = rssi;
    tx_msg.vcc_mv     = parsed.vcc_mv;
    tx_msg.adc_ch1_uv = parsed.adc_ch1_uv;

    if (k_msgq_put(&in100_tx_msgq, &tx_msg, K_NO_WAIT) != 0)                   /* 队列满时静默计数丢弃，绝不阻塞 BT 线程 */
    {
        relay_tx_drop_count++;
    }
}

int main(void)
{
    int err;
    in100_tx_msg_t tx_msg;
    uint8_t tx_frame[RELAY_TX_FRAME_LEN];
    int16_t temp_x10;
    uint16_t relay_id = 0U;

    if (!gpio_is_ready_dt(&led0))                                              /* 检查板载 LED0 所属 GPIO 外设就绪 */
    {
        return 0;
    }

    err = gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE);                  /* 初始化 LED0 为默认熄灭输出状态 */
    if (err != 0)
    {
        return 0;
    }

    if (!device_is_ready(relay_uart))                                          /* 检查连接中继的 UART0 外设就绪 */
    {
        return 0;
    }

    err = uart_irq_callback_user_data_set(relay_uart,
                                          relay_uart_isr_cb,
                                          NULL);                               /* 注册 UART0 中断接收回调 */
    if (err != 0)
    {
        return 0;
    }

    uart_irq_rx_enable(relay_uart);                                            /* 使能 UART0 接收中断以捕获中继应答 */

    err = bt_enable(NULL);                                                     /* 同步启动蓝牙协议栈 */
    if (err != 0)
    {
        return 0;
    }

    const struct bt_le_scan_param scan_param = {
        .type     = BT_LE_SCAN_TYPE_PASSIVE,                                   /* 被动扫描：只听不发 */
        .options  = BT_LE_SCAN_OPT_NONE,                                       /* 关闭重复包过滤 */
        .interval = BT_GAP_SCAN_FAST_INTERVAL_MIN,                             /* 扫描间隔 30 ms */
        .window   = BT_GAP_SCAN_FAST_WINDOW,                                   /* 扫描窗口 30 ms（100% 占空比） */
    };

    err = bt_le_scan_start(&scan_param, scan_recv_cb);                         /* 启动蓝牙广播扫描 */
    if (err != 0)
    {
        return 0;
    }

    while (1)
    {
        if (k_msgq_get(&in100_tx_msgq, &tx_msg, K_FOREVER) != 0)               /* 阻塞等待新收到的有效节点数据 */
        {
            continue;
        }

        if (!in100_adc_to_temp_x10(tx_msg.vcc_mv,
                                   tx_msg.adc_ch1_uv,
                                   &temp_x10))                                 /* NTC 温度换算，开路/短路异常丢弃不转发 */
        {
            relay_temp_err_count++;
            continue;
        }

        relay_build_temp_frame(tx_msg.node_id,
                               temp_x10,
                               tx_msg.rssi,
                               tx_frame);                                      /* 组装 13 字节板内 0x64 温度帧 */

        if (relay_send_frame_with_ack(tx_frame, &relay_id))                    /* 发送并等待中继应答（500 ms / 重发 1 次） */
        {
            relay_last_id = relay_id;
            relay_tx_ok_count++;
        }
        else
        {
            relay_tx_fail_count++;
        }

        k_msleep(RELAY_FRAME_GAP_MS);                                          /* 帧间保护间隔，留出中继处理余量 */
    }
}
