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
#define IN100_MFG_DATA_LEN      7U                                             /* 厂商段总长：2B ID + 1B ADVCNT + 2B ADC + 2B VCC */
#define IN100_COMPANY_ID_OFFSET 0U                                             /* 厂商 ID 在厂商段中的字节偏移 */
#define IN100_ADVCNT_OFFSET     2U                                             /* 广播计数 ADVCNT 字节偏移（1B） */
#define IN100_ADC_CH1_OFFSET    3U                                             /* ADC CH1 采样值字节偏移（小端 2B 补码） */
#define IN100_VCC_OFFSET        5U                                             /* VCC 供电电压字节偏移（小端 2B，单位 1 mV/LSB） */
#define IN100_ADC_LSB_NUM       25U                                            /* ADC CH1 分辨率分子：0.78125 mV/LSB = 25/32 mV */
#define IN100_ADC_LSB_DEN       32U                                            /* ADC CH1 分辨率分母 */
#define IN100_VCC_MIN_VALID_MV  1000U                                          /* IN100 有效供电电压下限（mV，芯片工作下限 1.1 V 留余量） */
#define IN100_VCC_MAX_VALID_MV  4000U                                          /* IN100 有效供电电压上限（mV，覆盖绝对最大耐压 3.9 V 且拦截负补码） */
#define IN100_NTC_R25_OHM       10000U                                         /* 当前外接 NTC 25 °C 标称阻值（Ω，换 100 kΩ NTC 时改 100000U） */
#define IN100_DIVIDER_R5_OHM    10000U                                         /* 当前下臂分压电阻 R5 阻值（Ω，改 R5 时同步修改） */
#define IN100_MAC_PREFIX_OFFSET 2U                                             /* MAC 固定前缀在 addr->a.val 中的偏移 */
#define IN100_MAC_PREFIX_LEN    4U                                             /* MAC 固定前缀字节长度（C6:C5:C4:C3） */
#define IN100_NODE_ID_OFFSET    0U                                             /* 节点编号在 addr->a.val 中的偏移（小端 2B） */
#define IN100_MAX_NODES         64U                                            /* 多节点记录表最大容量 */
#define IN100_DUP_WINDOW_MS     5000LL                                         /* 同节点相同 ADVCNT 去重时间窗（ms） */
#define IN100_TX_MSGQ_DEPTH     64U                                            /* 待发中继温度帧消息队列深度 */
#define RELAY_UART_NODE         DT_NODELABEL(uart0)                            /* 连接中继的 UART0 设备树节点 */
#define RELAY_FRAME_HEADER_0    0xFFU                                          /* 板内串口协议帧头第 0 字节 */
#define RELAY_FRAME_HEADER_1_TX 0xFEU                                          /* 板内串口发送帧头第 1 字节 */
#define RELAY_FRAME_HEADER_1_RX 0x00U                                          /* 板内串口中继应答帧头第 1 字节 */
#define RELAY_FRAME_HEADER_2    0x00U                                          /* 板内串口协议帧头第 2 字节（串口参数） */
#define RELAY_CMD_TEMP_REPORT   0x64U                                          /* 板内传输温度命令字 */
#define RELAY_FUNC_TEMP_REPORT  0x7FU                                          /* 子站上报温度功能码 */
#define RELAY_ADC_12BIT_MAX     0x0FFFU                                        /* 中继 12 位温度 AD 最大值（4095） */
#define RELAY_ADC_12BIT_FULL_SCALE 4096U                                       /* 中继 12 位查表满量程基数（2^12） */
#define RELAY_HUMIDITY_AD_RESERVED 0x0000U                                     /* 湿度 AD 预留字段默认值（当前填 0） */
#define RELAY_CRC16_INIT        0xFFFFU                                        /* CRC-16/MODBUS 初始值 */
#define RELAY_CRC16_POLY        0xA001U                                        /* CRC-16/MODBUS 反转多项式 */
#define RELAY_TX_FRAME_LEN      15U                                            /* 板内发送温度帧总长度（13B 载荷 + 2B CRC） */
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

/**
 * @brief IN100 广播载荷解析结果结构体
 */
typedef struct
{
    bool     matched;                                                          /* 是否命中 IN100 厂商特征 */
    uint8_t  adv_cnt;                                                          /* 广播计数器（1 字节循环计数） */
    int16_t  adc_ch1_raw;                                                      /* ADC CH1 原始采样码（16 位有符号补码） */
    uint16_t vcc_mv;                                                           /* 片内实测供电电压（mV，1 mV/LSB） */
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
    int16_t  last_adc_ch1_raw;                                                 /* 最近一次有效上报的 ADC CH1 原始补码 */
    uint16_t last_vcc_mv;                                                      /* 最近一次有效上报的供电电压（mV） */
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
    int16_t  temp_ad_raw;                                                      /* IN100 原始 ADC CH1 补码 */
    uint16_t vcc_mv;                                                           /* 片内实测供电电压（mV，1 mV/LSB） */
    uint16_t humidity_ad_raw;                                                  /* 湿度 AD 预留值（当前固定填 0x0000） */
    int8_t   rssi;                                                             /* 本次 BLE 接收信号强度（dBm） */
    uint8_t  reserved[3];                                                      /* 显式填充对齐至 12 字节 */
} in100_tx_msg_t;

BUILD_ASSERT(IN100_NTC_R25_OHM > 0U && IN100_DIVIDER_R5_OHM > 0U,
             "NTC R25 and R5 must be positive");
BUILD_ASSERT((sizeof(in100_tx_msg_t) % 4U) == 0U,
             "in100_tx_msg_t size must be 4-byte aligned");

K_MSGQ_DEFINE(in100_tx_msgq, sizeof(in100_tx_msg_t), IN100_TX_MSGQ_DEPTH, 4U); /* BT RX 到主线程的待发消息队列 */
K_MSGQ_DEFINE(relay_rx_byte_q, sizeof(uint8_t), RELAY_RX_BYTE_Q_DEPTH, 1U);    /* UART0 中断接收字节队列 */

static uint32_t relay_tx_drop_count;                                           /* 发送队列满导致的丢包计数 */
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
 * @brief 按实测 VCC 等比例换算 IN100 ADC 采样值为中继 12 位温度 AD 码
 *
 * 采用无浮点 64 位整数运算抵消 IN100 供电电压波动，同时按 NTC R25 与
 * 下臂分压电阻 R5 将实际分压比统一重映射到中继查表基准（10 kΩ + 10 kΩ，
 * 满量程基数 4096）。对负零漂、异常供电电压（含负补码及错配 vccUnit）
 * 及分压饱和情况执行钳位保护。
 *
 * @param[in] adc_raw IN100 原始 16 位有符号 ADC CH1 采样码（25/32 mV/LSB）
 * @param[in] vcc_mv  IN100 片内实测供电电压（mV，1 mV/LSB）
 *
 * @return 换算后的 12 位无符号温度 AD 码（0 ~ 4095）
 */
static uint16_t relay_adc_vcc_to_12bit(int16_t adc_raw, uint16_t vcc_mv)
{
    uint64_t adc_scaled;
    uint64_t vcc_scaled;
    uint64_t num;
    uint64_t den;
    uint64_t ad12;

    if (adc_raw <= 0)                                                          /* 负零漂钳位至 0 */
    {
        return 0U;
    }

    if (vcc_mv < IN100_VCC_MIN_VALID_MV || vcc_mv > IN100_VCC_MAX_VALID_MV)    /* 拦截除零、负补码回绕及错配 vccUnit */
    {
        return 0U;
    }

    adc_scaled = (uint64_t)(uint32_t)adc_raw * IN100_ADC_LSB_NUM;              /* 与 VCC 同量纲比较（单位：1/32 mV） */
    vcc_scaled = (uint64_t)vcc_mv * IN100_ADC_LSB_DEN;
    if (adc_scaled >= vcc_scaled)                                              /* 防止分母下溢并钳位至 4095 */
    {
        return RELAY_ADC_12BIT_MAX;
    }

    num = (uint64_t)RELAY_ADC_12BIT_FULL_SCALE *
          (uint64_t)IN100_NTC_R25_OHM * adc_scaled;
    den = (uint64_t)IN100_DIVIDER_R5_OHM * (vcc_scaled - adc_scaled) +
          (uint64_t)IN100_NTC_R25_OHM * adc_scaled;
    ad12 = (num + (den / 2ULL)) / den;                                         /* 四舍五入整数除法 */

    if (ad12 > RELAY_ADC_12BIT_MAX)                                            /* 超出 12 位满量程时钳位至 4095 */
    {
        return RELAY_ADC_12BIT_MAX;
    }

    return (uint16_t)ad12;
}

/**
 * @brief 组装 15 字节板内传输温度命令帧（命令字 0x64）
 *
 * 帧布局：FF FE 00 64 [子站号大端2B] 7F [温度AD大端2B] [RSSI 1B] [等级 1B]
 * [湿度AD大端2B] [CRC小端2B]。
 *
 * @param[in]  sub_id      16 位子站号（大端写入帧内）
 * @param[in]  temp_ad     12 位温度 AD 码（由 ADC 与 VCC 等比例换算得到）
 * @param[in]  rssi        BLE 实测有符号 RSSI（单位：dBm）
 * @param[in]  humidity_ad 16 位湿度 AD 预留码（大端写入帧内，当前为 0x0000）
 * @param[out] frame       输出 15 字节完整串口发送帧缓冲区
 */
static void relay_build_temp_frame(uint16_t sub_id,
                                   uint16_t temp_ad,
                                   int8_t rssi,
                                   uint16_t humidity_ad,
                                   uint8_t frame[RELAY_TX_FRAME_LEN])
{
    uint16_t crc;

    frame[0] = RELAY_FRAME_HEADER_0;                                           /* 固定帧头 0xFF */
    frame[1] = RELAY_FRAME_HEADER_1_TX;                                        /* 固定帧头 0xFE */
    frame[2] = RELAY_FRAME_HEADER_2;                                           /* 串口设置参数类型 0x00 */
    frame[3] = RELAY_CMD_TEMP_REPORT;                                          /* 板内传输温度命令 0x64 */
    sys_put_be16(sub_id, &frame[4]);                                           /* 子站号（高字节在前） */
    frame[6] = RELAY_FUNC_TEMP_REPORT;                                         /* 功能码 0x7F（子站上报温度） */
    sys_put_be16(temp_ad, &frame[7]);                                          /* 12 位温度 AD 码（高字节在前） */
    frame[9] = (uint8_t)rssi;                                                  /* BLE 实测有符号 RSSI 原始字节 */
    frame[10] = relay_rssi_to_level(rssi);                                     /* 按 BLE RSSI 分档的信号等级（0~4） */
    sys_put_be16(humidity_ad, &frame[11]);                                     /* 湿度 AD 预留位（高字节在前，当前填 0） */

    crc = relay_crc16_modbus(frame, RELAY_TX_FRAME_LEN - 2U);                  /* 计算前 13 字节 CRC-16/MODBUS */
    sys_put_le16(crc, &frame[13]);                                             /* CRC 低字节在前、高字节在后 */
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
 * @brief 经 UART0 发送 15 字节温度帧并等待中继应答（支持超时重发）
 *
 * 每次发送前清空残留接收字节，阻塞发出 15 字节后等待中继回复；
 * 若在 RELAY_ACK_TIMEOUT_MS 内未收到合法应答，则按配置最多重发 RELAY_TX_MAX_RETRIES 次。
 *
 * @param[in]  frame        待发送的 15 字节完整帧缓冲区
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
 * 长度 7 字节且厂商 ID 为 0x0505；命中后提取 1 字节 ADVCNT，并按小端序
 * 提取 2 字节有符号补码 ADC CH1 原始采样值与 2 字节 VCC 供电电压（mV）。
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
            parsed->adc_ch1_raw = (int16_t)sys_get_le16(&data->data[IN100_ADC_CH1_OFFSET]);
            parsed->vcc_mv      = sys_get_le16(&data->data[IN100_VCC_OFFSET]); /* 提取 2 字节供电电压（mV） */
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
    node->last_adc_ch1_raw = parsed->adc_ch1_raw;
    node->last_vcc_mv      = parsed->vcc_mv;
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
    in100_tx_msg_t tx_msg = { 0 };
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

    bt_data_parse(ad, in100_ad_parse_cb, &parsed);                             /* 第 3 层过滤并解析 ADVCNT、ADC CH1 与 VCC */

    if (!parsed.matched)
    {
        return;
    }

    if (!in100_node_record(node_id, rssi, &parsed, NULL))                      /* 按编号 + ADVCNT 过滤三信道重复上报 */
    {
        return;
    }

    tx_msg.node_id         = node_id;                                          /* 封装待发消息，非阻塞入队给主线程处理 */
    tx_msg.temp_ad_raw     = parsed.adc_ch1_raw;
    tx_msg.vcc_mv          = parsed.vcc_mv;
    tx_msg.humidity_ad_raw = RELAY_HUMIDITY_AD_RESERVED;
    tx_msg.rssi            = rssi;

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
    uint16_t temp_ad_12bit;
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

        temp_ad_12bit = relay_adc_vcc_to_12bit(tx_msg.temp_ad_raw,
                                               tx_msg.vcc_mv);                 /* 按实测 VCC 等比例换算为 12 位 AD 码 */
        relay_build_temp_frame(tx_msg.node_id,
                               temp_ad_12bit,
                               tx_msg.rssi,
                               tx_msg.humidity_ad_raw,
                               tx_frame);                                      /* 组装 15 字节板内 0x64 温度帧 */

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
