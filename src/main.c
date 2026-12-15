#include <stdbool.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define IN100_COMPANY_ID        0x0505U                                        /* InPlay 厂商识别码 */
#define IN100_MFG_DATA_LEN      5U                                             /* 厂商段总长：2B ID + 2B ADVCNT + 1B VCC */
#define IN100_COMPANY_ID_OFFSET 0U                                             /* 厂商 ID 在厂商段中的字节偏移 */
#define IN100_ADVCNT_OFFSET     2U                                             /* 广播计数 ADVCNT 字节偏移（大端 2B） */
#define IN100_VCC_OFFSET        4U                                             /* 电压码 VCC 字节偏移（1B） */
#define IN100_VCC_MV_X100       3125U                                          /* 电压步进 31.25 mV/LSB 的 100 倍定点数 */
#define IN100_NAME_MAX_LEN      32U                                            /* 广播设备名缓冲区上限（含结束符） */
#define LED0_NODE               DT_ALIAS(led0)                                 /* 板载收包指示灯设备树节点 */

static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);    /* LED0 GPIO 描述符 */

/**
 * @brief IN100 广播载荷解析结果结构体
 */
typedef struct
{
    bool     matched;                                                          /* 是否命中 IN100 厂商特征 */
    bool     has_name;                                                         /* 是否包含完整设备名字段 */
    char     name[IN100_NAME_MAX_LEN];                                         /* 节点设备名（以空字符结尾） */
    uint16_t adv_cnt;                                                          /* 广播计数器（大端序解析） */
    uint8_t  vcc_raw;                                                          /* 原始供电电压码（31.25 mV/LSB） */
    uint32_t vcc_mv;                                                           /* 换算后的供电电压（单位：mV） */
} in100_adv_data_t;

/**
 * @brief 广播 TLV 字段解析回调（第 2 层过滤 + 载荷字段提取）
 *
 * 由 bt_data_parse() 逐段调用：提取可选的完整设备名（0x09），并校验
 * 厂商自定义数据段（0xFF）是否满足长度 5 字节且厂商 ID 为 0x0505；
 * 命中后按大端序提取 ADVCNT 并将 VCC 原始码按纯整数换算为毫伏值。
 *
 * @param[in]  data      当前遍历到的广播 AD 字段结构体指针
 * @param[out] user_data 指向 in100_adv_data_t 解析结果结构体的指针
 *
 * @return false 厂商特征与设备名均已提取完成，提前停止遍历
 * @return true  继续遍历后续 AD 字段
 */
static bool in100_ad_parse_cb(struct bt_data *data, void *user_data)
{
    in100_adv_data_t *parsed = (in100_adv_data_t *)user_data;

    switch (data->type)
    {
    case BT_DATA_NAME_COMPLETE:                                                /* 提取可选完整设备名（类型 0x09） */
    {
        size_t name_len = MIN(data->data_len, sizeof(parsed->name) - 1U);

        memcpy(parsed->name, data->data, name_len);
        parsed->name[name_len] = '\0';
        parsed->has_name = true;
        break;
    }

    case BT_DATA_MANUFACTURER_DATA:                                            /* 校验并解析厂商数据段（类型 0xFF） */
        if (data->data_len == IN100_MFG_DATA_LEN &&
            sys_get_le16(&data->data[IN100_COMPANY_ID_OFFSET]) == IN100_COMPANY_ID)
        {
            parsed->matched = true;
            parsed->adv_cnt = sys_get_be16(&data->data[IN100_ADVCNT_OFFSET]);  /* 大端序提取 2 字节广播计数 */
            parsed->vcc_raw = data->data[IN100_VCC_OFFSET];                    /* 提取 1 字节原始电压码 */
            parsed->vcc_mv  = ((uint32_t)parsed->vcc_raw * IN100_VCC_MV_X100) / 100U;
        }
        break;

    default:
        break;
    }

    return !(parsed->matched && parsed->has_name);                             /* 厂商段与设备名都找到后再提前结束 */
}

/**
 * @brief 蓝牙广播收包回调函数
 *
 * 空中每收到一包 BLE 广播数据时，由蓝牙协议栈自动调用。
 * 执行双层通用过滤与载荷解析，命中后输出节点信息、解析字段与原始字节，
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

    if (type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND)                               /* 第 1 层过滤：仅保留不可连接广播 (0x03) */
    {
        return;
    }

    net_buf_simple_save(ad, &ad_state);                                        /* 保存缓冲区读取状态，避免解析消耗原数据 */
    bt_data_parse(ad, in100_ad_parse_cb, &parsed);                             /* 第 2 层过滤并解析设备名、ADVCNT 与 VCC */
    net_buf_simple_restore(ad, &ad_state);                                     /* 恢复缓冲区状态以打印完整原始载荷 */

    if (!parsed.matched)
    {
        return;
    }

    if (!parsed.has_name)                                                      /* 无设备名时填充占位字符串供延迟日志拷贝 */
    {
        memcpy(parsed.name, "N/A", sizeof("N/A"));
    }

    LOG_INF("IN100 Addr: %s, Name: %s, RSSI: %d dBm, ADVCNT: %u, VCC: %u.%03u V (%u mV, raw=0x%02X)",
            bt_addr_le_str(addr),
            parsed.name,
            rssi,
            parsed.adv_cnt,
            parsed.vcc_mv / 1000U,
            parsed.vcc_mv % 1000U,
            parsed.vcc_mv,
            parsed.vcc_raw);
    LOG_HEXDUMP_INF(ad->data, ad->len, "Raw AD");                              /* 打印原始广播载荷字节便于对照验算 */
    (void)gpio_pin_toggle_dt(&led0);                                           /* 翻转板载 LED0 指示收到目标包 */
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
