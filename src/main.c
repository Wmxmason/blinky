#include <stdbool.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define IN100_COMPANY_ID        0x0505U                                        /* InPlay 厂商识别码 */
#define IN100_MFG_DATA_LEN      5U                                             /* 厂商段总长：2B ID + 2B ADVCNT + 1B VCC */
#define LED0_NODE               DT_ALIAS(led0)                                 /* 板载收包指示灯设备树节点 */

static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_NODE, gpios);    /* LED0 GPIO 描述符 */

/**
 * @brief 广播 TLV 字段解析过滤回调（第 2 层过滤）
 *
 * 由 bt_data_parse() 逐段调用，校验是否包含长度恰好为 5 字节且
 * 厂商 ID 为 0x0505（InPlay）的厂商自定义数据段（0xFF）。
 *
 * @param[in]  data      当前遍历到的广播 AD 字段结构体指针
 * @param[out] user_data 指向 bool 命中标志的指针
 *
 * @return false 命中目标特征，提前停止遍历
 * @return true  未命中，继续遍历下一段 AD 字段
 */
static bool in100_ad_filter_cb(struct bt_data *data, void *user_data)
{
    bool *matched = (bool *)user_data;

    if (data->type != BT_DATA_MANUFACTURER_DATA)                               /* 仅检查 0xFF 厂商自定义数据段 */
    {
        return true;
    }

    if (data->data_len == IN100_MFG_DATA_LEN &&                                /* 校验段长与 InPlay 厂商 ID */
        sys_get_le16(data->data) == IN100_COMPANY_ID)
    {
        *matched = true;
        return false;                                                          /* 命中目标，提前结束 TLV 遍历 */
    }

    return true;                                                               /* 继续遍历后续 AD 字段 */
}

/**
 * @brief 蓝牙广播收包回调函数
 *
 * 空中每收到一包 BLE 广播数据时，由蓝牙协议栈自动调用。
 * 执行双层通用过滤，命中后输出 MAC、RSSI 与原始载荷字节并翻转 LED0。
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
    bool is_in100 = false;

    if (type != BT_GAP_ADV_TYPE_ADV_NONCONN_IND)                               /* 第 1 层过滤：仅保留不可连接广播 (0x03) */
    {
        return;
    }

    net_buf_simple_save(ad, &ad_state);                                        /* 保存缓冲区读取状态，避免解析消耗原数据 */
    bt_data_parse(ad, in100_ad_filter_cb, &is_in100);                          /* 第 2 层过滤：遍历 TLV 校验厂商段特征 */
    net_buf_simple_restore(ad, &ad_state);                                     /* 恢复缓冲区状态以打印完整原始载荷 */

    if (!is_in100)
    {
        return;
    }

    LOG_INF("IN100 Addr: %s, RSSI: %d dBm, Len: %u",
            bt_addr_le_str(addr), rssi, ad->len);
    LOG_HEXDUMP_INF(ad->data, ad->len, "Raw AD");                              /* 打印原始广播载荷字节 */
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
