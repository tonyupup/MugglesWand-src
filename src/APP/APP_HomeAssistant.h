#pragma once

#include <Arduino.h>
#include <stdbool.h>

// ============================================================
// Home Assistant MQTT 应用
// ============================================================
// 通过 MQTT 把魔杖手势发布到 Home Assistant，并利用 HA 的 MQTT
// 自动发现创建 Event 实体与设备触发器。
//
// 配置（重启生效）：
//   config wifi <ssid>
//   config wifi-pass <password>
//   config mqtt <broker-host>
//   config mqtt-port <port>
//   config mqtt-user <user>
//   config mqtt-pass <password>
//
// 绑定（事件名必填，仅允许小写字母、数字、下划线，1~31 字符）：
//   map bind <gesture> ha <event_name>
// ============================================================

void APP_HomeAssistant_init(void);

bool APP_HomeAssistant_validate(const char *parameter);
bool APP_HomeAssistant_execute(const char *parameter);

/**
 * @brief 把音量旋钮的步进结果推送到 MQTT
 *
 * @param steps     步数（正=增，负=减）
 * @param angle_deg 当前修正角度（度）
 *
 * @details 由 ha_task 在排空 s_volume_queue 时调用。与 BLE 完全解耦：
 *          即使没有连接任何蓝牙主机，只要 WiFi/MQTT 在线就能发布数值。
 *          设备未配置 WiFi/MQTT 时队列仍会被创建，事件被静默丢弃，
 *          不会因为 HA 未启用而导致音量模式异常。
 */
void APP_HomeAssistant_volume_feed(int32_t steps, float angle_deg);

// ha status：打印 WiFi/MQTT 连接状态、主题与 HA 绑定数量
void APP_HomeAssistant_console(const char *args);
