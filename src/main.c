#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/addr.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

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
#define LED0_NODE               DT_ALIAS(led0)                                 /* 板载收包指示灯设备树节点 */

static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);    /* LED0 GPIO 描述符 */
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

    LOG_WRN("Node table full (%u), evicting slot %u (ID 0x%04X)",
            IN100_MAX_NODES,
            (unsigned int)oldest_idx,
            (unsigned int)in100_nodes[oldest_idx].node_id);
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
 * @return true  本次为有效新上报，应继续输出与硬件指示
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
 * 多节点三信道去重，仅在确认有效新上报后输出节点编号、解析字段与原始字节，
 * 并翻转板载 LED0 作为物理收包指示。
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
    struct net_buf_simple_state ad_state;
    in100_adv_data_t parsed = { 0 };
    uint16_t node_id = 0U;
    size_t node_idx = 0U;
    uint32_t adc_abs_uv;
    const char *adc_sign = "";

    if (type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND)                               /* 第 1 层过滤：仅保留不可连接广播 (0x03) */
    {
        return;
    }

    if (!in100_mac_extract_node_id(addr, &node_id))                            /* 第 2 层过滤：校验 MAC 前缀并提取编号 */
    {
        return;
    }

    net_buf_simple_save(ad, &ad_state);                                        /* 保存缓冲区读取状态，避免解析消耗原数据 */
    bt_data_parse(ad, in100_ad_parse_cb, &parsed);                             /* 第 3 层过滤并解析 ADVCNT、VCC 与 ADC1 */
    net_buf_simple_restore(ad, &ad_state);                                     /* 恢复缓冲区状态以打印完整原始载荷 */

    if (!parsed.matched)
    {
        return;
    }

    if (!in100_node_record(node_id, rssi, &parsed, &node_idx))                 /* 按编号 + ADVCNT 过滤三信道重复上报 */
    {
        return;
    }

    if (parsed.adc_ch1_uv < 0)                                                 /* 提取符号位与绝对值用于安全拆分小数毫伏 */
    {
        adc_sign = "-";
        adc_abs_uv = (uint32_t)(-(int64_t)parsed.adc_ch1_uv);
    }
    else
    {
        adc_abs_uv = (uint32_t)parsed.adc_ch1_uv;
    }

    LOG_INF("IN100 [%u] ID: 0x%04X, Addr: %s, RSSI: %d dBm, ADVCNT: %u, "
            "VCC: %u.%03u V (%u mV, raw=0x%02X), "
            "ADC1: %s%u.%03u mV (raw=%d/0x%04X), RX: %u, DUP: %u",
            (unsigned int)node_idx,
            (unsigned int)node_id,
            bt_addr_le_str(addr),
            (int)rssi,
            (unsigned int)parsed.adv_cnt,
            (unsigned int)(parsed.vcc_mv / 1000U),
            (unsigned int)(parsed.vcc_mv % 1000U),
            (unsigned int)parsed.vcc_mv,
            (unsigned int)parsed.vcc_raw,
            adc_sign,
            (unsigned int)(adc_abs_uv / 1000U),
            (unsigned int)(adc_abs_uv % 1000U),
            (int)parsed.adc_ch1_raw,
            (unsigned int)(uint16_t)parsed.adc_ch1_raw,
            (unsigned int)in100_nodes[node_idx].rx_count,
            (unsigned int)in100_nodes[node_idx].dup_count);
    LOG_HEXDUMP_INF(ad->data, ad->len, "Raw AD");                              /* 打印原始广播载荷字节便于对照验算 */
    (void)gpio_pin_toggle_dt(&led0);                                           /* 翻转板载 LED0 指示收到有效新上报 */
}

int main(void)
{
    int err;

    if (!gpio_is_ready_dt(&led0))                                              /* 检查板载 LED0 所属 GPIO 外设就绪 */
    {
        LOG_ERR("LED0 GPIO device not ready");
        return 0;
    }

    err = gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE);                  /* 初始化 LED0 为默认熄灭输出状态 */
    if (err != 0)
    {
        LOG_ERR("LED0 configure failed (err %d)", err);
        return 0;
    }

    err = bt_enable(NULL);                                                     /* 同步启动蓝牙协议栈 */
    if (err != 0)
    {
        LOG_ERR("Bluetooth init failed (err %d)", err);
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
        LOG_ERR("Scanning failed to start (err %d)", err);
        return 0;
    }

    LOG_INF("Scanning successfully started");

    while (1)
    {
        k_sleep(K_SECONDS(10));                                                /* 主线程休眠，收包由蓝牙后台线程触发回调 */
    }
}
