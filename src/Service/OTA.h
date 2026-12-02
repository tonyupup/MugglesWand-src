#pragma once
#include <Arduino.h>

/**
 * @brief 进入 OTA 模式，启动升级用的 HTTP 服务
 *
 * @details 会按当前网络状态自动选择接入方式：
 *  - STA 已连接：保留局域网链路，浏览器直接访问设备在路由器上的 IP
 *  - 无可用 STA：回落到独占 SoftAP（192.168.4.1），需人手连到魔杖热点
 *
 * 两种方式都会先释放 AP 侧的 80 端口；AP 控制台与 OTA 使用不同的
 * AsyncWebServer 实例，不能同时监听同一端口，因此 OTA 期间控制面板不可用。
 */
void OTA_begin();

/// @brief OTA 服务的访问地址（STA 方式为设备局域网 IP，AP 方式为 192.168.4.1）
IPAddress OTA_get_ip();

/**
 * @brief 退出 OTA 模式，把网络交还给上层
 *
 * @details STA 方式只重启 Web/TCP/mDNS 服务，链路全程未动；
 *          AP 方式会释放 SoftAP 并走 network_resume() 完整恢复。
 *          上传成功或失败后自动调用，也可由 Console 的 `ota` 二次命令触发。
 */
void OTA_release(void);

// OTA 是否处于激活状态（用于让 `ota` 命令二次触发时退出）
bool OTA_is_running(void);
