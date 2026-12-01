#pragma once

#include <Arduino.h>
#include <stdint.h>

// ==================== WiFi 网络管理接口 ====================
// 统一管理 AP / STA / ESP-NOW 的射频资源，以及 TCP/Web 服务。
// 开机时由 network_init() 根据 DeviceConfig 决定走 AP 还是 STA；
// Web/TCP 服务与 AP 射频解耦，两种模式下都可用。

// 启动网络：有 WiFi 配置则连接 STA，否则开 AP；同时启动 TCP/Web 服务
void network_init(void);

// 是否配置了 WiFi STA（SSID 非空）
bool network_is_sta_configured(void);

// WiFi STA 服务是否开启（运行时可切换）
bool network_is_sta_enabled(void);

// STA 是否已连接并拿到 IP
bool network_is_sta_connected(void);

// ==================== WiFi STA 控制接口 ====================
// 开/关 WiFi STA：关闭时断开连接并停止自动重连，AP 与 ESP-NOW 不受影响
void wifi_toggle(void);

// 当前射频信道是否允许 ESP-NOW（ESP-NOW 依赖信道 1）
bool network_espnow_allowed(void);

// 由 Service 任务处理 WiFi 事件
void network_handle_sta_got_ip(int32_t channel);
void network_handle_sta_disconnected(void);

// OTA 接管网络前调用：停止 Web/TCP/mDNS/AP/STA/ESP-NOW
void network_suspend(void);

/**
 * @brief OTA 的前置准备：优先保留 STA 链路，只让出 80 端口
 *
 * @return true  = STA 已连接，链路保留，OTA 走局域网（调用方用 localIP）
 *         false = 没有可用 STA，调用方应回落到 network_suspend() + SoftAP
 *
 * @details OTA 用的是同步 WebServer(80)，与 AP 侧的 AsyncWebServer(80) 冲突，
 *          必须先停掉 Web/TCP/mDNS 服务。与 network_suspend() 的区别是：
 *          这里不断开 STA、不切 WiFi 模式，因此设备在路由器上仍然可达，
 *          用户不必手动连到魔杖热点就能打开 OTA 页面。
 */
bool network_ota_prepare(void);

/// @brief OTA 结束（STA 方式）：重新启动 Web/TCP/mDNS，STA 链路全程未动
void network_ota_finish(void);

// OTA 放弃接管后调用（上传失败 / 超时 / 用户退出）：
// 重新协商射频模式并恢复 Web/TCP/mDNS 服务。
// 注意：network_suspend() 会把 s_network_suspended 置 true 且没有任何其它
// 路径会清零，若不在 OTA 结束后调用本函数，网络会一直处于悬停状态
// （wifi/ap/espnow 命令全部被忽略、MQTT 永远离线），只能靠重启恢复。
void network_resume(void);

// 网络是否处于 OTA 悬停状态
bool network_is_suspended(void);

// BLE 启动后调用：此后禁止把 WiFi 射频降到 WIFI_MODE_NULL。
// ESP32-S3 上 NimBLE 与 WiFi 共用射频，BLE 运行期间 WiFi.mode(WIFI_OFF)
// 会破坏共存状态机并导致设备重启。
void network_lock_rf(void);

// mDNS 主机名（STA 模式由 BLE 名称 + MAC 后缀生成；未启动时为空串）
const char *network_get_mdns_hostname(void);

// ==================== AP 控制接口 ====================
void ap_toggle(void);
bool ap_is_running(void);
void ap_print(const char *buffer, size_t length);

// ==================== ESP-NOW 控制接口 ====================
void espnow_toggle(void);
bool espnow_is_running(void);
bool espnow_send_data(const uint8_t *data, size_t len);
