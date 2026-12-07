#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rtthread.h"
#include "rtdevice.h"
#include "drivers/sdio.h"
#include "card.h"
#include "wifi/wifi_conf.h"
#include "wifi/wifi_util.h"
#include "net_stack_intf.h"
#include "customer_rtos_service.h"

/* Realtek headers use DBG_INFO(...) as a vendor logger. Keep that macro
 * separate while rtdbg.h defines RT-Thread's numeric log-level constants. */
#pragma push_macro("DBG_INFO")
#undef DBG_INFO
#define DBG_TAG "realtek.wifi"
#define DBG_LVL 2
#include <rtdbg.h>
#pragma pop_macro("DBG_INFO")

static rt_int32_t realtek_probe(struct rt_mmcsd_card* card);
static rt_err_t wlan_get_mac(struct rt_wlan_device* wlan, rt_uint8_t mac[]);
static void wlan_log_tx_power(const char* ifname);
static void realtek_apply_country(void);
static void realtek_restore_sta_settings(const char* model_name);
static const char* realtek_model_name(void);

/* Reported when the library cannot read the signal strength. */
#define REALTEK_RSSI_UNKNOWN (-100)

/* Settle time between stopping and restarting the chip when its efuse autoload
 * has to be retried. */
#ifndef REALTEK_AUTOLOAD_RETRY_DELAY_MS
#define REALTEK_AUTOLOAD_RETRY_DELAY_MS 100
#endif
#ifndef REALTEK_JOIN_RETRY_DELAY_MS
#define REALTEK_JOIN_RETRY_DELAY_MS 100
#endif
#ifndef REALTEK_COUNTRY_CODE
#define REALTEK_COUNTRY_CODE "CN"
#endif
/* Largest received frame staged per interface: a full Ethernet frame with room
 * for a VLAN tag, rounded up to a cache line. */
#ifndef REALTEK_RX_FRAME_MAX
#define REALTEK_RX_FRAME_MAX 1600
#endif

#if defined(REALTEK_SDIO_RTL8189FTV)
#define RTL8189FTV_EFUSE_MAP_ID                 0x8129U
#define RTL8189FTV_EFUSE_THERMAL_METER_ADDR     0xBAU
#define RTL8189FTV_EFUSE_TX_PWR_CAL_RATE_ADDR   0xC8U
#define RTL8189FTV_EFUSE_DEFAULT_THERMAL_METER  0x18U
#define RTL8189FTV_PPG_BB_GAIN_2G_TXA_OFFSET    0x00EEU
#define RTL8189FTV_PPG_THERMAL_OFFSET           0x00EFU
#define RTL8189FTV_THERMAL_K_MEAN_OFFSET        5
#define RTL8189FTV_RF_REG_RC_CORNER             0x1BU
#define RTL8189FTV_RF_REG_TX_GAIN_OFFSET        0x55U
#define RTL8189FTV_RF_TX_GAIN_OFFSET_MASK       0x0FC000U
#define RTL8189FTV_RF_REG_TXPA_GAIN             0x56U
#define RTL8189FTV_RF_REG_DEBUG                 0xDFU
#define RTL8189FTV_RF_DEBUG_RC_CORNER_VAL       0x00140U
#define RTL8189FTV_RF_RC_CORNER_SDIO_VAL        0x00C6CU
/* Private layout of libwlan_rtl8189FTV_v1_1.a.  Recheck all of these if the
 * library is replaced:
 *  - rltk_wlan_info[0].dev -> ((void **)dev)[2] -> *priv is the adapter; the
 *    library's own rltk_wlan_map_read() walks the same chain.
 *  - Hal_EfuseParseThermalMeter_8188F() loads HalData from adapter + 0x2338
 *    and stores the eFuse 0xBA thermal meter at HalData + 70.
 *  - platform/sdio/wifi_io.c matches the final BB 0x0E34 write of
 *    _phy_iq_calibrate_8188f().
 * realtek_apply_kfree_trim() checks the thermal byte before writing it and
 * skips the write, with a warning, if the layout no longer matches. */
#define RTL8189FTV_ADAPTER_HAL_DATA_OFFSET      0x2338U
#define RTL8189FTV_HAL_DATA_THERMAL_OFFSET      70U

extern unsigned char rltk_wlan_info[];
extern void Efuse_PowerSwitch(void *pAdapter, uint8_t bWrite, uint8_t PwrState);
extern uint8_t efuse_OneByteRead(void *pAdapter, uint16_t addr, uint8_t *data,
                                 uint8_t bPseudoTest);
extern uint32_t rtw_hal_read_rfreg(void *pAdapter, uint32_t eRFPath,
                                   uint32_t RegAddr, uint32_t BitMask);
extern void rtw_hal_write_rfreg(void *pAdapter, uint32_t eRFPath,
                                uint32_t RegAddr, uint32_t BitMask,
                                uint32_t Data);

static void *realtek_get_wlan0_adapter(void)
{
    void *dev;
    void *priv;

    if (!rltk_wlan_running(0))
        return NULL;

    dev = *(void * const *)rltk_wlan_info;
    if (dev == NULL)
        return NULL;
    priv = ((void * const *)dev)[2];
    if (priv == NULL)
        return NULL;
    return *(void * const *)priv;
}

/* libwlan_rtl8189FTV_v1_1.a was compiled without CONFIG_RF_POWER_TRIM, so it
 * skips physical eFuse 0xEE/0xEF KFree calibration and leaves RF 0x55[19:14]
 * untrimmed.  Mirror rtl8189FS_linux Hal_EfuseParseKFreeData_8188F() and
 * rtw_rf_set_tx_gain_offset() here after every wifi_on(). */
static void realtek_apply_kfree_trim(const char *model_name)
{
    void *padapter;
    uint8_t pg_pwrtrim = 0xFF;
    uint8_t pg_therm = 0xFF;
    uint8_t map[RTL8189FTV_EFUSE_TX_PWR_CAL_RATE_ADDR + 1];

    padapter = realtek_get_wlan0_adapter();
    if (padapter == NULL) {
        LOG_W("%s KFree: wlan0 adapter unavailable", model_name);
        return;
    }

    Efuse_PowerSwitch(padapter, 0, 1);
    efuse_OneByteRead(padapter, RTL8189FTV_PPG_BB_GAIN_2G_TXA_OFFSET,
                      &pg_pwrtrim, 0);
    efuse_OneByteRead(padapter, RTL8189FTV_PPG_THERMAL_OFFSET, &pg_therm, 0);
    Efuse_PowerSwitch(padapter, 0, 0);

    if (pg_pwrtrim != 0xFF) {
        uint8_t raw = pg_pwrtrim & 0x0FU;
        int8_t bb_gain;
        uint32_t write_val;
        uint32_t rf55_before;
        uint32_t rf55_after;

        if (raw == 0x0FU)
            bb_gain = 0;
        else if (raw & 0x01U)
            bb_gain = (int8_t)(raw >> 1);
        else
            bb_gain = (int8_t)(-(int)(raw >> 1));

        write_val = (uint32_t)(bb_gain < 0 ? -bb_gain : bb_gain) |
                    (bb_gain > 0 ? (1U << 5) : 0U);
        rf55_before = rtw_hal_read_rfreg(padapter, 0,
                                         RTL8189FTV_RF_REG_TX_GAIN_OFFSET,
                                         0xFFFFFFFFU);
        rtw_hal_write_rfreg(padapter, 0, RTL8189FTV_RF_REG_TX_GAIN_OFFSET,
                            RTL8189FTV_RF_TX_GAIN_OFFSET_MASK, write_val);
        rf55_after = rtw_hal_read_rfreg(padapter, 0,
                                        RTL8189FTV_RF_REG_TX_GAIN_OFFSET,
                                        0xFFFFFFFFU);
        LOG_I("%s KFree RF 0x55: 0x%05x -> 0x%05x (0xEE=0x%02x, bb_gain=%d)",
              model_name, (unsigned int)rf55_before, (unsigned int)rf55_after,
              pg_pwrtrim, (int)bb_gain);
    }

    {
        uint32_t rfdf_before = rtw_hal_read_rfreg(padapter, 0,
                                                  RTL8189FTV_RF_REG_DEBUG,
                                                  0xFFFFFFFFU);
        uint32_t rf56_before = rtw_hal_read_rfreg(padapter, 0,
                                                  RTL8189FTV_RF_REG_TXPA_GAIN,
                                                  0xFFFFFFFFU);
        uint32_t rf56_after;

        /* Match rtl8189FS_linux PHY_RF6052SetBandwidth8188F() (SDIO): ensure
         * RF 0xDF[11] (PA/PAD debug override) is cleared and apply SDIO RC
         * corner calibration (RF 0xDF=0x00140, RF 0x1B=0x00C6C). */
        rtw_hal_write_rfreg(padapter, 0, RTL8189FTV_RF_REG_DEBUG,
                            0xFFFFFU, RTL8189FTV_RF_DEBUG_RC_CORNER_VAL);
        rtw_hal_write_rfreg(padapter, 0, RTL8189FTV_RF_REG_RC_CORNER,
                            0xFFFFFU, RTL8189FTV_RF_RC_CORNER_SDIO_VAL);
        rf56_after = rtw_hal_read_rfreg(padapter, 0,
                                        RTL8189FTV_RF_REG_TXPA_GAIN,
                                        0xFFFFFFFFU);
        LOG_I("%s RF init: 0xDF=0x%05x->0x%05x, 0x56=0x%05x->0x%05x",
              model_name, (unsigned int)rfdf_before,
              (unsigned int)RTL8189FTV_RF_DEBUG_RC_CORNER_VAL,
              (unsigned int)rf56_before, (unsigned int)rf56_after);
    }

    if (pg_therm != 0xFF &&
        rltk_wlan_map_read(map, sizeof(map)) == 0 &&
        ((map[RTL8189FTV_EFUSE_TX_PWR_CAL_RATE_ADDR] >> 5) & 0x01U)) {
        uint8_t raw = pg_therm & 0x1FU;
        int8_t therm_off;
        uint8_t base_therm = map[RTL8189FTV_EFUSE_THERMAL_METER_ADDR];
        uint8_t *hal_data = *(uint8_t * const *)((uint8_t *)padapter +
                                                 RTL8189FTV_ADAPTER_HAL_DATA_OFFSET);

        if (raw == 0x1FU)
            therm_off = 0;
        else if (raw & 0x01U)
            therm_off = (int8_t)(raw >> 1);
        else
            therm_off = (int8_t)(-(int)(raw >> 1));
        therm_off -= RTL8189FTV_THERMAL_K_MEAN_OFFSET;

        if (base_therm == 0xFF)
            base_therm = RTL8189FTV_EFUSE_DEFAULT_THERMAL_METER;
        if (hal_data == NULL) {
            LOG_W("%s KFree thermal skipped: HalData unavailable", model_name);
        } else {
            static uint8_t last_trimmed;
            uint8_t cur = hal_data[RTL8189FTV_HAL_DATA_THERMAL_OFFSET];
            int trimmed = (int)base_therm - (int)therm_off;
            if (trimmed < 1)
                trimmed = 1;
            else if (trimmed > 0x3F)
                trimmed = 0x3F;

            /* The library stores the eFuse value here, or the default when it
             * is blank; a previous trim may have replaced it if the library did
             * not parse the eFuse again.  Anything else means the hard-coded
             * offsets no longer fit the linked library, so do not write. */
            if (cur != base_therm && (last_trimmed == 0 || cur != last_trimmed)) {
                LOG_W("%s KFree thermal skipped: HalData+%u is %u, expected %u; "
                      "adapter layout does not match the library",
                      model_name, RTL8189FTV_HAL_DATA_THERMAL_OFFSET,
                      (unsigned int)cur, (unsigned int)base_therm);
            } else {
                hal_data[RTL8189FTV_HAL_DATA_THERMAL_OFFSET] = (uint8_t)trimmed;
                last_trimmed = (uint8_t)trimmed;
                LOG_I("%s KFree thermal: %u -> %u (0xEF=0x%02x, offset=%d)",
                      model_name, base_therm, (unsigned int)trimmed,
                      pg_therm, (int)therm_off);
            }
        }
    }
}
#endif

/* Full fallback address embedded in the RTL8733BS vendor library.  The shared
 * 00:e0:4c prefix is also a valid Realtek OUI, so compare the complete value. */
#if defined(REALTEK_SDIO_RTL8733BS)
static const rt_uint8_t realtek_default_mac[ETH_ALEN] =
    { 0x00, 0xe0, 0x4c, 0x87, 0x00, 0x00 };
#endif

struct sdio_func* wifi_sdio_func;
struct rt_sdio_function* rtt_sdio_func;
static struct rt_wlan_device wlan_sta, wlan_ap;
static rt_bool_t wlan_sta_registered;
static rt_bool_t wlan_ap_registered;
static volatile rt_bool_t wlan_sta_joining;

void Set_WLAN_Power_On(void)
{
}

void Set_WLAN_Power_Off(void)
{
}

static rt_int32_t realtek_remove(struct rt_mmcsd_card* card)
{
    rt_int32_t ret = RT_EOK;
    rt_int32_t err;

    (void)card;

    if (wifi_sdio_func != NULL) {
        err = wifi_off();
        if (err < 0)
            return -RT_EIO;
    }

    if (wlan_ap_registered) {
        if (wlan_ap.mode != RT_WLAN_NONE)
            rt_wlan_set_mode(wlan_ap.device.parent.name, RT_WLAN_NONE);
        rt_wlan_dev_unregister(&wlan_ap);
        wlan_ap_registered = RT_FALSE;
    }

    if (wlan_sta_registered) {
        if (wlan_sta.mode != RT_WLAN_NONE)
            rt_wlan_set_mode(wlan_sta.device.parent.name, RT_WLAN_NONE);
        rt_wlan_dev_unregister(&wlan_sta);
        wlan_sta_registered = RT_FALSE;
    }

    if (rtt_sdio_func != NULL) {
        sdio_set_drvdata(rtt_sdio_func, NULL);
        err = sdio_disable_func(rtt_sdio_func);
        if (err != RT_EOK && ret == RT_EOK)
            ret = err;
    }

    rt_free(wifi_sdio_func);
    wifi_sdio_func = NULL;
    rtt_sdio_func = NULL;
    Set_WLAN_Power_Off();

    return ret;
}

#define PRODUCT_RTL8189FTV (0xf179)
#define PRODUCT_RTL8733BS (0xb733)

static struct rt_sdio_device_id realtek_id[] = {
#if defined (REALTEK_SDIO_RTL8189FTV)
    { SDIO_ANY_FUNC_ID, 0x024c, PRODUCT_RTL8189FTV },
#elif defined (REALTEK_SDIO_RTL8733BS)
    { SDIO_ANY_FUNC_ID, 0x024c, PRODUCT_RTL8733BS },
#else
    ERROR
#endif
};

static struct rt_sdio_driver realtek_drv = {
    "realtek-wifi",
    realtek_probe,
    realtek_remove,
    realtek_id,
};

int realtek_init(void)
{
    rt_int32_t ret;

    Set_WLAN_Power_On();

    ret = sdio_register_driver(&realtek_drv);
    if (ret != RT_EOK && ret != -RT_EEMPTY) {
        LOG_E("SDIO driver registration failed: %d", ret);
        Set_WLAN_Power_Off();
        return ret;
    }
    return RT_EOK;
}
INIT_COMPONENT_EXPORT(realtek_init);

void wlan_event_indication(rtw_event_indicate_t event, char* buf, int buf_len)
{
    if (event == WIFI_EVENT_DISCONNECT) {
        /* Suppress firmware disconnect notifications generated while
         * wlan_join() is still attempting or retrying association; wlan_join()
         * reports CONNECT or CONNECT_FAIL when it completes. */
        if (!wlan_sta_joining)
            rt_wlan_dev_indicate_event_handle(&wlan_sta, RT_WLAN_DEV_EVT_DISCONNECT, NULL);
    } else if (event == WIFI_EVENT_STA_ASSOC || event == WIFI_EVENT_STA_DISASSOC) {
        struct rt_wlan_buff buff;
        struct rt_wlan_info wlan_info;
        memset(&wlan_info, 0, sizeof(wlan_info));
        buff.data = &wlan_info;
        buff.len = sizeof(struct rt_wlan_info);
        if (event == WIFI_EVENT_STA_ASSOC) {
            if (buf == NULL || buf_len < 10 + sizeof(wlan_info.bssid))
                return;
            memcpy(wlan_info.bssid, buf + 10, sizeof(wlan_info.bssid));
            rt_wlan_dev_indicate_event_handle(&wlan_ap, RT_WLAN_DEV_EVT_AP_ASSOCIATED, &buff);
        } else {
            if (buf == NULL || buf_len < sizeof(wlan_info.bssid))
                return;
            memcpy(wlan_info.bssid, buf, sizeof(wlan_info.bssid));
            rt_wlan_dev_indicate_event_handle(&wlan_ap, RT_WLAN_DEV_EVT_AP_DISASSOCIATED, &buff);
        }
    }
}

/* One staging buffer per interface instead of an allocation per frame.  Each
 * index is fed by its own library receive path and rt_wlan_dev_report_data()
 * has copied the frame out before this returns, so the buffer is free again by
 * the next call for that index.  At line rate this was a malloc/free pair for
 * every packet. */
static rt_uint8_t ethernetif_rx_frame[2][REALTEK_RX_FRAME_MAX]
    __attribute__((aligned(4)));

void ethernetif_recv(int idx, int total_len)
{
    struct eth_drv_sg sg_list;

    if ((idx != 0 && idx != 1) || total_len <= 0 || !rltk_wlan_running(idx))
        return;

    if (total_len > REALTEK_RX_FRAME_MAX) {
        /* Consume it anyway so the library does not keep re-offering it. */
        LOG_W("dropping %d byte frame on wlan%d, limit is %d",
              total_len, idx, REALTEK_RX_FRAME_MAX);
        total_len = REALTEK_RX_FRAME_MAX;
        sg_list.buf = (uintptr_t)ethernetif_rx_frame[idx];
        sg_list.len = total_len;
        rltk_wlan_recv(idx, &sg_list, 1);
        return;
    }

    sg_list.buf = (uintptr_t)ethernetif_rx_frame[idx];
    sg_list.len = total_len;

    rltk_wlan_recv(idx, &sg_list, 1);
    rt_wlan_dev_report_data(idx == 0 ? &wlan_sta : &wlan_ap,
                            (void*)sg_list.buf, total_len);
}

/* Nothing to do: the chip is powered, its firmware downloaded and both
 * interfaces created in realtek_probe() before either device is registered. */
static rt_err_t wlan_init(struct rt_wlan_device* wlan)
{
    (void)wlan;
    return RT_EOK;
}

/* The station and AP roles are separate rt_wlan devices here, each already bound
 * to its own library interface index, so there is no mode to switch. */
static rt_err_t wlan_mode(struct rt_wlan_device* wlan, rt_wlan_mode_t mode)
{
    (void)wlan;
    (void)mode;
    return RT_EOK;
}

static rtw_result_t scan_result_handler(rtw_scan_handler_result_t* malloced_scan_result)
{
    struct rt_wlan_buff buff;
    struct rt_wlan_info wlan_info;
    struct rt_wlan_device* wlan = malloced_scan_result->user_data;

    if (malloced_scan_result->scan_complete == RTW_TRUE) {
        rt_wlan_dev_indicate_event_handle(wlan, RT_WLAN_DEV_EVT_SCAN_DONE, NULL);
        return RTW_SUCCESS;
    }
    rtw_scan_result_t* record = &malloced_scan_result->ap_details;
    /* rtw_security_t is numerically identical to the rt_wlan counterpart. */
    wlan_info.security = record->security;
#if defined(REALTEK_SDIO_RTL8189FTV)
    /* The RTL8189FTV library leaves record->band at its zero-filled value,
     * which means 5 GHz in this API even though the chip is 2.4-GHz-only. */
    wlan_info.band = RT_802_11_BAND_2_4GHZ;
#else
    /* Channel is reliable with older dual-band library builds which did not
     * populate the band member of rtw_scan_result_t. */
    if (record->channel >= 1 && record->channel <= 14)
        wlan_info.band = RT_802_11_BAND_2_4GHZ;
    else if (record->channel > 14)
        wlan_info.band = RT_802_11_BAND_5GHZ;
    else
        wlan_info.band = record->band;
#endif
    /* rtw_scan_result_t carries no rate, so leave it unreported rather than
     * inventing one; this is why the Mbps column of "wifi scan" reads 0. */
    wlan_info.datarate = 0;
    wlan_info.channel = record->channel;
    wlan_info.rssi = record->signal_strength;
    wlan_info.ssid.len = record->SSID.len;
    memcpy(wlan_info.ssid.val, record->SSID.val, sizeof(wlan_info.ssid.val));
    memcpy(wlan_info.bssid, record->BSSID.octet, sizeof(wlan_info.bssid));
    wlan_info.hidden = 0;    /* Not reported by the library either. */
    buff.data = &wlan_info;
    buff.len = sizeof(struct rt_wlan_info);
    rt_wlan_dev_indicate_event_handle(wlan, RT_WLAN_DEV_EVT_SCAN_REPORT, &buff);

    return RTW_SUCCESS;
}

static rt_err_t wlan_scan(struct rt_wlan_device* wlan, struct rt_scan_info* scan_info)
{
    int ret;

    ret = wifi_scan_networks(scan_result_handler, wlan);

    return ret ? -RT_ERROR : 0;
}

static rt_err_t wlan_join(struct rt_wlan_device* wlan, struct rt_sta_info* sta_info)
{
    int ret;
    int reason;

    if (wifi_is_up(RTW_AP_INTERFACE)) {
        wifi_off();
        rt_thread_mdelay(20);
        rt_wlan_dev_indicate_event_handle(&wlan_ap, RT_WLAN_DEV_EVT_AP_STOP, NULL);
        if (wifi_on(RTW_MODE_STA) < 0) {
            LOG_E("STA interface restart failed");
            ret = -RT_EIO;
            goto out;
        }
        realtek_restore_sta_settings(realtek_model_name());
    }

    /* The vendor BSSID join ABI embeds a 32-bit pointer in ioctl payload data
     * and is not safe on K230's RV64 build. Use the firmware's established
     * SSID association path for both Realtek variants. */
    wlan_sta_joining = RT_TRUE;
    ret = wifi_connect(sta_info->ssid.val, sta_info->security, sta_info->key.val,
        sta_info->ssid.len, sta_info->key.len, 0, NULL);
    reason = wifi_get_last_error();
    if (ret == RTW_ERROR &&
        (reason == RTW_NONE_NETWORK || reason == RTW_CONNECT_FAIL)) {
        /* The firmware performs another scan for an SSID join and can miss the
         * target or reject the first association attempt immediately after
         * switching channels. Retry generic transient failures once without
         * masking key and handshake errors. */
        LOG_W("join %.*s transient failure reason=%d; retrying",
              sta_info->ssid.len, sta_info->ssid.val, reason);
        rt_thread_mdelay(REALTEK_JOIN_RETRY_DELAY_MS);
        ret = wifi_connect(sta_info->ssid.val, sta_info->security,
            sta_info->key.val, sta_info->ssid.len, sta_info->key.len, 0, NULL);
    }
    if (ret == RTW_SUCCESS)
        wlan_log_tx_power(WLAN0_NAME);
    else
        LOG_W("join %.*s failed: rtw=%d reason=%d",
              sta_info->ssid.len, sta_info->ssid.val,
              ret, wifi_get_last_error());
out:
    rt_wlan_dev_indicate_event_handle(&wlan_sta, ret ? RT_WLAN_DEV_EVT_CONNECT_FAIL :
        RT_WLAN_DEV_EVT_CONNECT, NULL);
    /* Stop suppressing only after CONNECT is reported, so a later disconnect
     * cannot reach the manager ahead of it.  One that arrived after
     * wifi_connect() confirmed the link was swallowed, so check again. */
    wlan_sta_joining = RT_FALSE;
    if (ret == RTW_SUCCESS && wifi_is_connected_to_ap() != RTW_SUCCESS) {
        LOG_W("link lost while join %.*s was completing",
              sta_info->ssid.len, sta_info->ssid.val);
        rt_wlan_dev_indicate_event_handle(&wlan_sta, RT_WLAN_DEV_EVT_DISCONNECT, NULL);
    }

    return ret == RTW_SUCCESS ? RT_EOK : -RT_ERROR;
}

static rt_err_t wlan_softap(struct rt_wlan_device* wlan, struct rt_ap_info* ap_info)
{
    int ret;
    uint8_t mac[ETH_ALEN];
    struct rt_wlan_buff buff = {NULL, 0};

    if (!wifi_is_up(RTW_STA_INTERFACE)) {
        LOG_W("STA interface is not running");
        ret = -RT_EIO;
        goto out;
    }

    if (!wifi_is_up(RTW_AP_INTERFACE)) {
        /* WLAN0 is kept for STA; add WLAN1 without restarting the driver. */
        if (wifi_on_coAP(RTW_MODE_STA_AP) < 0) {
            LOG_E("AP interface start failed");
            ret = -RT_EIO;
            goto out;
        }
    }

    ret = wifi_start_ap(ap_info->ssid.val, ap_info->security, ap_info->key.val,
                        ap_info->ssid.len, ap_info->key.len, ap_info->channel);
    if (ret == RTW_SUCCESS)
        wlan_log_tx_power(WLAN1_NAME);

    if (ret == RTW_SUCCESS && wlan_get_mac(&wlan_ap, mac) == RT_EOK) {
        buff.data = mac;
        buff.len = ETH_ALEN;
    }

out:
    rt_wlan_dev_indicate_event_handle(&wlan_ap,
        ret == RTW_SUCCESS ? RT_WLAN_DEV_EVT_AP_START : RT_WLAN_DEV_EVT_AP_STOP,
        buff.data != NULL ? &buff : NULL);

    return ret;
}

static rt_err_t wlan_disconnect(struct rt_wlan_device* wlan)
{
    if (wifi_is_connected_to_ap() != RTW_SUCCESS) {
        rt_wlan_dev_indicate_event_handle(wlan, RT_WLAN_DEV_EVT_DISCONNECT,
                                          NULL);
        return RT_EOK;
    }

    /* wlan_event_indication() forwards the firmware's disconnect event.  Do
     * not complete the RT-Thread request before that teardown has finished. */
    return wifi_disconnect() < 0 ? -RT_EIO : RT_EOK;
}

static rt_err_t wlan_ap_stop(struct rt_wlan_device* wlan)
{
    if (wifi_is_up(RTW_AP_INTERFACE)) {
        if (wifi_off_coAP() < 0) {
            LOG_E("AP interface stop failed");
            return -RT_EIO;
        }
    }

    rt_wlan_dev_indicate_event_handle(&wlan_ap, RT_WLAN_DEV_EVT_AP_STOP, NULL);
    return RT_EOK;
}

static rt_err_t wlan_ap_deauth(struct rt_wlan_device* wlan, rt_uint8_t mac[])
{
    if (wlan != &wlan_ap || mac == NULL)
        return -RT_EINVAL;
    if (!wifi_is_up(RTW_AP_INTERFACE))
        return -RT_EIO;

    return wext_del_station(WLAN1_NAME, mac) < 0 ? -RT_EIO : RT_EOK;
}

static rt_err_t wlan_scan_stop(struct rt_wlan_device* wlan)
{
    (void)wlan;
    /* The library exposes no scan-abort entry point. */
    return -RT_ENOSYS;
}

static int wlan_get_rssi(struct rt_wlan_device* wlan)
{
    int32_t rssi = 0;

    (void)wlan;
    /* 0 dBm would read as a perfect signal; report the noise floor instead,
     * matching the default of the userspace netmgmt HAL. */
    if (wifi_get_rssi(&rssi) != RTW_SUCCESS)
        return REALTEK_RSSI_UNKNOWN;

    return rssi;
}

static void wlan_log_tx_power(const char* ifname)
{
    uint8_t poweridx[20];
    uint8_t min[3] = {UINT8_MAX, UINT8_MAX, UINT8_MAX};
    uint8_t max[3] = {0, 0, 0};
    static const uint8_t first[3] = {0, 4, 12};
    static const uint8_t end[3] = {4, 12, 20};
    int group;
    int i;

    if (wext_get_tx_power(ifname, poweridx) < 0) {
        LOG_W("RF %s: unable to read TX power indices", ifname);
        return;
    }

    for (group = 0; group < 3; group++) {
        for (i = first[group]; i < end[group]; i++) {
            if (poweridx[i] < min[group])
                min[group] = poweridx[i];
            if (poweridx[i] > max[group])
                max[group] = poweridx[i];
        }
    }

    LOG_I("RF %s: TX scale 100%%, calibrated indices CCK %u-%u, OFDM %u-%u, MCS %u-%u",
          ifname, min[0], max[0], min[1], max[1], min[2], max[2]);
}

/* The prebuilt library has LPS compiled in (rtw_pm_set_lps and friends are
 * defined in it), so power save is live whatever this project's autoconf.h says.
 * Dozing between beacons costs tens of milliseconds per burst, so probe turns it
 * off and this op is the only way back on. */
static int wlan_powersave_level;

static rt_err_t wlan_set_powersave(struct rt_wlan_device* wlan, int level)
{
    int ret;

    (void)wlan;
    if (level > 0)
        ret = wifi_enable_powersave();
    else
        ret = wifi_disable_powersave();
    if (ret < 0)
        return -RT_EIO;

    wlan_powersave_level = level > 0 ? level : 0;
    return RT_EOK;
}

static int wlan_get_powersave(struct rt_wlan_device* wlan)
{
    (void)wlan;
    return wlan_powersave_level;
}

/* Not wired up on purpose.  wifi_set_promisc() delivers captured frames through
 * a callback rather than the normal receive path, so passing no callback would
 * either fault inside the library or enable a capture that goes nowhere - worse
 * than refusing.  Mapping it properly means forwarding that callback into
 * rt_wlan, and the two disagree on the frame format, so leave it unimplemented
 * until something needs it. */
static rt_err_t wlan_cfg_promisc(struct rt_wlan_device* wlan, rt_bool_t start)
{
    (void)wlan;
    (void)start;
    return -RT_ENOSYS;
}

static rt_err_t wlan_cfg_filter(struct rt_wlan_device* wlan, struct rt_wlan_filter* filter)
{
    (void)wlan;
    (void)filter;
    return -RT_ENOSYS;
}

static rt_err_t wlan_cfg_mgnt_filter(struct rt_wlan_device* wlan, rt_bool_t start)
{
    (void)wlan;
    (void)start;
    return -RT_ENOSYS;
}

static const char* wlan_ifname(struct rt_wlan_device* wlan)
{
    if (wlan == &wlan_sta)
        return WLAN0_NAME;
    if (wlan == &wlan_ap)
        return WLAN1_NAME;
    return NULL;
}

static rt_err_t wlan_set_channel(struct rt_wlan_device* wlan, int channel)
{
    const char* ifname = wlan_ifname(wlan);

    if (ifname == NULL || channel <= 0 || channel > UINT8_MAX)
        return -RT_EINVAL;

    return wext_set_channel(ifname, (uint8_t)channel) < 0 ?
           -RT_EIO : RT_EOK;
}

static int wlan_get_channel(struct rt_wlan_device* wlan)
{
    const char* ifname = wlan_ifname(wlan);
    uint8_t channel = 0;

    if (ifname == NULL)
        return -RT_EINVAL;
    if (wext_get_channel(ifname, &channel) < 0)
        return -RT_EIO;

    return channel;
}

/* The library takes a two-character country string, which does not map onto
 * RT-Thread's ~250-entry rt_country_code_t without a translation table nobody
 * needs yet.  The domain is set once at probe from REALTEK_COUNTRY_CODE. */
static rt_err_t wlan_set_country(struct rt_wlan_device* wlan, rt_country_code_t country_code)
{
    (void)wlan;
    (void)country_code;
    return -RT_ENOSYS;
}

static rt_country_code_t wlan_get_country(struct rt_wlan_device* wlan)
{
    (void)wlan;
    return RT_COUNTRY_UNKNOWN;
}

/* Deliberately unsupported.  The SDK's wext_set_mac_address() is inside an
 * "#if 0" block, and the private command it would issue ("write_mac") lands on
 * the library's EX_WRITE_MAC handler, which programs the address into efuse -
 * one-time-programmable memory.  A routine rt_wlan_set_mac() call must not be
 * able to burn a fuse, so refuse instead.  The address comes from efuse at
 * power-on; see realtek_efuse_autoload_failed(). */
static rt_err_t wlan_set_mac(struct rt_wlan_device* wlan, rt_uint8_t mac[])
{
    (void)wlan;
    (void)mac;
    return -RT_ENOSYS;
}

static rt_err_t wlan_get_mac(struct rt_wlan_device* wlan, rt_uint8_t mac[])
{
    char addr[32];

    if (mac == NULL || wifi_get_mac_address(addr) != RTW_SUCCESS)
        return -RT_EIO;

    if (sscanf(addr, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", mac, mac + 1,
               mac + 2, mac + 3, mac + 4, mac + 5) != ETH_ALEN)
        return -RT_EIO;

    if (wlan == &wlan_ap)
        mac[5] = mac[5] + 1;

    return RT_EOK;
}

static int wlan_recv(struct rt_wlan_device* wlan, void* buff, int len)
{
    (void)wlan;
    (void)buff;
    (void)len;

    return -RT_ENOSYS;
}

static int wlan_send(struct rt_wlan_device* wlan, void* buff, int len)
{
    struct eth_drv_sg sg_list;
    int idx;

    if (wlan == &wlan_sta)
        idx = 0;
    else if (wlan == &wlan_ap)
        idx = 1;
    else
        return -RT_EINVAL;

    if (buff == NULL || len <= 0)
        return -RT_EINVAL;
    if (!rltk_wlan_running(idx))
        return -RT_EIO;

    sg_list.buf = (uintptr_t)buff;
    sg_list.len = len;

    return rltk_wlan_send(idx, &sg_list, 1, len) == 0 ? RT_EOK : -RT_EIO;
}

static int wlan_send_raw_frame(struct rt_wlan_device* wlan, void* buff, int len)
{
    (void)wlan;
    (void)buff;
    (void)len;
    return -RT_ENOSYS;
}

static const struct rt_wlan_dev_ops ops = {
    .wlan_init = wlan_init,
    .wlan_mode = wlan_mode,
    .wlan_scan = wlan_scan,
    .wlan_join = wlan_join,
    .wlan_softap = wlan_softap,
    .wlan_disconnect = wlan_disconnect,
    .wlan_ap_stop = wlan_ap_stop,
    .wlan_ap_deauth = wlan_ap_deauth,
    .wlan_scan_stop = wlan_scan_stop,
    .wlan_get_rssi = wlan_get_rssi,
    .wlan_set_powersave = wlan_set_powersave,
    .wlan_get_powersave = wlan_get_powersave,
    .wlan_cfg_promisc = wlan_cfg_promisc,
    .wlan_cfg_filter = wlan_cfg_filter,
    .wlan_cfg_mgnt_filter = wlan_cfg_mgnt_filter,
    .wlan_set_channel = wlan_set_channel,
    .wlan_get_channel = wlan_get_channel,
    .wlan_set_country = wlan_set_country,
    .wlan_get_country = wlan_get_country,
    .wlan_set_mac = wlan_set_mac,
    .wlan_get_mac = wlan_get_mac,
    .wlan_recv = wlan_recv,
    .wlan_send = wlan_send,
    .wlan_send_raw_frame = wlan_send_raw_frame,
};

/* The chip loads its efuse into a shadow map during initialization.  When that
 * map is invalid the driver substitutes defaults for the MAC, crystal trim and
 * TX power tables without returning an initialization error. */
static rt_bool_t realtek_efuse_data_invalid(const char *model_name)
{
#if defined(REALTEK_SDIO_RTL8189FTV)
    rt_uint8_t map_id[2] = {0};
    rt_uint16_t id;

    /* ReadAdapterInfo8188FS validates these same first two shadow-map bytes.
     * Reading them here distinguishes invalid/unreadable efuse contents from
     * a coincidental use of the library's fallback MAC address. */
    if (rltk_wlan_map_read(map_id, sizeof(map_id)) < 0) {
        LOG_W("%s efuse shadow map could not be read", model_name);
        return RT_TRUE;
    }

    id = (rt_uint16_t)map_id[0] | ((rt_uint16_t)map_id[1] << 8);
    if (id != RTL8189FTV_EFUSE_MAP_ID) {
        LOG_W("%s efuse map ID is 0x%04x, expected 0x%04x",
              model_name, (unsigned int)id,
              (unsigned int)RTL8189FTV_EFUSE_MAP_ID);
        return RT_TRUE;
    }

    return RT_FALSE;
#else
    rt_uint8_t mac[ETH_ALEN] = {0};

    if (wlan_get_mac(&wlan_sta, mac) != RT_EOK)
        return RT_FALSE;    /* Cannot tell; assume the chip is fine. */

    return rt_memcmp(mac, realtek_default_mac,
                     sizeof(realtek_default_mac)) == 0;
#endif
}

/* Repeat the vendor initialization once.  If the data is still invalid, fail
 * this probe so the board layer can tear the SDIO card down, toggle REG_ON and
 * enumerate it again. */
static rt_err_t realtek_recover_efuse_autoload(const char *model_name)
{
    if (!realtek_efuse_data_invalid(model_name))
        return RT_EOK;

    LOG_W("%s efuse data is invalid; retrying initialization", model_name);
    if (wifi_off() < 0) {
        LOG_E("%s could not be stopped for a retry", model_name);
        /* Vendor threads may still reference the SDIO function. Tell the core
         * to retain the card instead of freeing it after this probe fails. */
        return -RT_EBUSY;
    }
    rt_thread_mdelay(REALTEK_AUTOLOAD_RETRY_DELAY_MS);
    if (wifi_on(RTW_MODE_STA) < 0) {
        LOG_E("%s re-initialization failed", model_name);
        return -RT_EIO;
    }

    if (realtek_efuse_data_invalid(model_name)) {
        LOG_E("%s efuse data is still invalid; requesting a board reset",
              model_name);
        return -RT_EIO;
    } else {
        LOG_I("%s efuse autoload recovered on retry", model_name);
    }
    return RT_EOK;
}

/* Establish the regulatory domain explicitly rather than inheriting whatever
 * default the driver picked.  The SDK offers a _WEAK wifi_set_country_code()
 * hook for this, but wifi_conf.h declares it weak, so an override defined here
 * would stay weak too and the linker would choose arbitrarily between the two;
 * call this from probe instead. */
static void realtek_apply_country(void)
{
    static char country_code[] = REALTEK_COUNTRY_CODE;
    uint8_t plan = 0;

    if (wext_set_country(WLAN0_NAME, (u8 *)country_code) < 0) {
        LOG_W("failed to apply country code %s", country_code);
        return;
    }
    if (wifi_get_channel_plan(&plan) == 0)
        LOG_I("country %s applied, channel plan 0x%02x", country_code, plan);
    else
        LOG_I("country %s applied", country_code);
}

static const char* realtek_model_name(void)
{
    if (wifi_sdio_func == NULL)
        return "realtek";
    return PRODUCT_RTL8189FTV == wifi_sdio_func->device ?
           "rtl8189ftv" : "rtl8733bs";
}

static void realtek_restore_sta_settings(const char* model_name)
{
#if defined(REALTEK_SDIO_RTL8189FTV)
    realtek_apply_kfree_trim(model_name);
#endif
    realtek_apply_country();

    /* Start with power save off (or restore the user-selected level after a
     * STA restart): the library dozes between beacons otherwise, which costs
     * far more throughput than it saves here. */
    if (wlan_powersave_level > 0) {
        if (wifi_enable_powersave() < 0)
            LOG_W("%s could not enable power save", model_name);
    } else {
        if (wifi_disable_powersave() < 0)
            LOG_W("%s could not disable power save", model_name);
    }
}

static rt_int32_t realtek_probe(struct rt_mmcsd_card* card)
{
    const char *model_name;
    rt_int32_t ret;

    if (card == NULL || card->sdio_function[0] == NULL ||
        card->sdio_function[1] == NULL)
        return -RT_EINVAL;
    if (wifi_sdio_func != NULL || rtt_sdio_func != NULL)
        return -RT_EBUSY;

    wifi_sdio_func = rt_calloc(1, sizeof(struct sdio_func));
    if (wifi_sdio_func == NULL)
        return -RT_ENOMEM;

    rtt_sdio_func = card->sdio_function[1];
    sdio_set_drvdata(rtt_sdio_func, wifi_sdio_func);

    ret = sdio_enable_func(rtt_sdio_func);
    if (ret != RT_EOK)
        goto fail;

    ret = sdio_set_block_size(rtt_sdio_func, 512);
    if (ret != RT_EOK)
        goto fail_disable_sdio;

    wifi_sdio_func->max_blksize = rtt_sdio_func->max_blk_size;
    wifi_sdio_func->cur_blksize = rtt_sdio_func->cur_blk_size;
    if (!wifi_sdio_func->max_blksize)
    {
        wifi_sdio_func->max_blksize = wifi_sdio_func->cur_blksize;
        LOG_W("function CIS reported zero max block size; using configured size %u",
              wifi_sdio_func->max_blksize);
    }
    wifi_sdio_func->enable_timeout = rtt_sdio_func->enable_timeout_val;
    wifi_sdio_func->num = rtt_sdio_func->num;
    wifi_sdio_func->vendor = rtt_sdio_func->manufacturer;
    wifi_sdio_func->device = rtt_sdio_func->product;
    wifi_sdio_func->num_info = 0;
    model_name = realtek_model_name();

    if (wifi_on(RTW_MODE_STA) < 0) {
        LOG_E("%s initialization failed", model_name);
        ret = -RT_EIO;
        goto fail_disable_sdio;
    }

    ret = realtek_recover_efuse_autoload(model_name);
    if (ret == -RT_EBUSY)
        return ret;
    if (ret != RT_EOK)
        goto fail_wifi;

    realtek_restore_sta_settings(model_name);

    ret = rt_wlan_dev_register_auto(&wlan_sta, model_name, RT_WLAN_STATION,
                                    RT_WLAN_TRANSPORT_SDIO, &ops, NULL);
    if (ret != RT_EOK)
        goto fail_wifi;
    wlan_sta_registered = RT_TRUE;

    ret = rt_wlan_dev_register_auto(&wlan_ap, model_name, RT_WLAN_AP,
                                    RT_WLAN_TRANSPORT_SDIO, &ops, NULL);
    if (ret != RT_EOK)
        goto fail_wifi;
    wlan_ap_registered = RT_TRUE;

    ret = rt_wlan_set_mode(wlan_sta.device.parent.name, RT_WLAN_STATION);
    if (ret != RT_EOK)
        goto fail_wifi;

    ret = rt_wlan_set_mode(wlan_ap.device.parent.name, RT_WLAN_AP);
    if (ret != RT_EOK)
        goto fail_wifi;

    return RT_EOK;

fail_wifi:
    if (wifi_off() < 0) {
        LOG_E("cleanup failed after probe error %d", ret);
        /* Keep the backing card and function alive while the vendor driver is
         * still running; sdio_register_card() recognizes this condition. */
        return -RT_EBUSY;
    }
    if (wlan_ap_registered) {
        if (wlan_ap.mode != RT_WLAN_NONE)
            rt_wlan_set_mode(wlan_ap.device.parent.name, RT_WLAN_NONE);
        rt_wlan_dev_unregister(&wlan_ap);
        wlan_ap_registered = RT_FALSE;
    }
    if (wlan_sta_registered) {
        if (wlan_sta.mode != RT_WLAN_NONE)
            rt_wlan_set_mode(wlan_sta.device.parent.name, RT_WLAN_NONE);
        rt_wlan_dev_unregister(&wlan_sta);
        wlan_sta_registered = RT_FALSE;
    }
fail_disable_sdio:
    sdio_disable_func(rtt_sdio_func);
fail:
    sdio_set_drvdata(rtt_sdio_func, NULL);
    rt_free(wifi_sdio_func);
    wifi_sdio_func = NULL;
    rtt_sdio_func = NULL;
    return ret;
}
