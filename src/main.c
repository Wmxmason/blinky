#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/**
 * @brief 蓝牙广播收包回调函数
 *
 * 空中每收到一包 BLE 广播数据时，由蓝牙协议栈自动调用。
 *
 * @param addr 发送方 BLE MAC 地址指针
 * @param rssi 接收信号强度指示（单位：dBm，通常为负值）
 * @param type 广播包类型（如可连接/不可连接/扫描响应等）
 * @param ad   承载广播载荷数据的缓冲区指针
 */
static void scan_recv_cb(const bt_addr_le_t *addr,
						 int8_t rssi,
                         uint8_t type, 
						 struct net_buf_simple *ad)
{
    LOG_INF("Addr: %s, RSSI: %d dBm, Len: %u",
            bt_addr_le_str(addr), rssi, ad->len);
}

int main(void)
{
    int err;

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
