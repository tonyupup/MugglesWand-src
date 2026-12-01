/*
    OTA服务，用于通过WiFi进行固件更新
*/
#include <Arduino.h>
#include "OTA.h"
#include "HAL/HAL.h"
#include "HAL/WS2812_Animation/AnimProgress.hpp"
#include "HAL/WS2812_Animation/AnimBreathe.hpp"
#include "Service/AP.h"
#include "Service/DeviceConfig.h"
#include <WiFi.h>
#include <WebServer.h>
#include <ElegantOTA.h>

/************ Web服务器 ************/
WebServer server(80);

/************ OTA状态 ************/
unsigned long ota_progress_millis = 0;
uint8_t ota_progress_pct = 0;     // OTA 进度百分比（0~100），供 AnimProgress 读取
static size_t ota_total_size = 0; // 本次上传的总字节数（固件 + multipart 头部开销）

/************ OTA IP地址 ************/
static IPAddress ota_ip;

/************ OTA 运行状态 ************/
// ota_running：OTA 已被激活（重复 ota 命令只打印提示）
// ota_serving：OTA 的 WebServer 正在监听（server.stop() 只能调一次）
static bool ota_running = false;
static bool ota_serving = false;

// OTA 期间是否保留了 STA 链路。
//   true  = 走局域网升级：浏览器访问设备在路由器上的 IP
//   false = 回落到原有的 SoftAP 方式：连魔杖热点后访问 192.168.4.1
static bool ota_over_sta = false;

// 定义在下方；onOTAEnd 需要在上传结束时恢复网络
static void OTA_release_impl(void);

/************ OTA回调 ************/
static void onOTAStart()
{
    DualSerial.println("[OTA] update started!");
    ota_progress_pct = 0;
    ota_total_size = 0;

    // 启动进度条动画
    HAL::ws2812_set_overlay(new AnimProgress(ota_progress_pct));
}

static void onOTAProgress(size_t current, size_t final)
{
    // 注意：ESP32 核心 WebServer 的 upload.totalSize（即这里的 final）是
    // “已处理字节数”的累计值，不是固件总大小，不能用来算百分比。
    // 总量只能取本次 POST 请求的 Content-Length（含约 200 字节 multipart 开销）。
    (void) final;
    if (ota_total_size == 0)
    {
        int content_length = server.clientContentLength();
        if (content_length > 0)
            ota_total_size = (size_t)content_length;
    }

    if (millis() - ota_progress_millis > 500)
    {
        ota_progress_millis = millis();
        if (ota_total_size > 0)
        {
            ota_progress_pct = (uint8_t)(((uint64_t)current * 100) / ota_total_size);
            if (ota_progress_pct > 99) // 100% 留给 onOTAEnd 置位
                ota_progress_pct = 99;
        }
        DualSerial.printf("[OTA] Progress: %u / %u bytes (%u%%)\n",
                          (unsigned)current, (unsigned)ota_total_size, ota_progress_pct);
    }
}

static void onOTAEnd(bool success)
{
    if (success)
    {
        DualSerial.println("[OTA] update finished successfully!");
        ota_progress_pct = 100; // 确保进度条显示完成状态

        // 上传成功但固件不会立即切换：OTA 期间 network_suspend() 停掉的
        // WiFi/Web 必须在这里拉回来，否则设备要等到下一次重启才恢复联网。
        OTA_release_impl();
    }
    else
    {
        DualSerial.println("[OTA] update failed!");

        // 失败后设备继续跑旧固件，网络同样需要恢复，
        // 否则 wifi/ap 命令全部失效、MQTT 永远离线，只能靠重启。
        OTA_release_impl();
    }
}

static void OTA_release_impl(void)
{
    if (!ota_running)
        return;

    ota_running = false;

    if (ota_serving)
    {
        ota_serving = false;
        server.stop();
    }

    // 释放 OTA 占用的 SoftAP，把射频交还给 network 模块。
    // 注意：BLE 运行期间不要降到 WIFI_OFF（会破坏 WiFi/BLE 共存并重启），
    // network_resume() 内部的 update_rf_state() 会切到正确模式。
    if (ota_over_sta)
    {
        // STA 方式：链路一直没断，只需把 80 端口交还给 AP 侧的 Web 服务。
        // 绝不能碰 WiFi 模式，BLE 仍在运行。
        ota_over_sta = false;
        network_ota_finish();
        DualSerial.println("[OTA] OTA mode released, LAN services restored");
        return;
    }

    WiFi.softAPdisconnect(true);

    network_resume();

    DualSerial.println("[OTA] OTA mode released, network restored");
}

void OTA_release(void)
{
    OTA_release_impl();
}

bool OTA_is_running(void)
{
    return ota_running;
}

/************ OTA循环 ************/
static void OTA_loop(void *param)
{
    while (1)
    {
        if (ota_serving)
        {
            server.handleClient();
            ElegantOTA.loop();
        }
        vTaskDelay(10);
    }
}

IPAddress OTA_get_ip()
{
    return ota_ip;
}

/************ OTA启动 ************/
void OTA_begin()
{
    char ap_ssid[33];
    char ap_password[64];
    device_config_get_ap(ap_ssid, sizeof(ap_ssid), ap_password, sizeof(ap_password));

    if (ota_running)
    {
        DualSerial.println("[OTA] Already running (send `ota` again to exit)");
        if (ota_over_sta)
        {
            DualSerial.printf("[OTA] Reachable at: http://%s/update\n",
                              ota_ip.toString().c_str());
        }
        else
        {
            DualSerial.print("[OTA] SSID: ");
            DualSerial.println(ap_ssid);
            DualSerial.print("[OTA] Password: ");
            DualSerial.println(ap_password);
            DualSerial.println("[OTA] Open browser: http://192.168.4.1/update");
        }
        return;
    }
    ota_running = true;

    // 优先走 STA：设备已经连上路由器时，直接在同一局域网里升级，
    // 不必断开 WiFi 再让用户手动切到魔杖热点。
    //
    // 关键前提是端口：AP 侧的 AsyncWebServer 占着 80，而 OTA 用的是另一个
    // 同步 WebServer(80)，两者不能共存。network_ota_prepare() 只停掉
    // Web/TCP 服务并释放 80 端口，STA 链路保持不变。
    ota_over_sta = network_ota_prepare();

    if (ota_over_sta)
    {
        ota_ip = WiFi.localIP();
        DualSerial.println("[OTA] Keeping STA link, serving on LAN");

        // STA 模式下 BLE 仍在运行，绝不能降到 WIFI_OFF/WIFI_AP：
        // ESP32-S3 的 WiFi 与 NimBLE 共用射频，拆装射频会破坏共存状态机。
        // 这里不需要改模式，链路已经是 WIFI_STA。
    }
    else
    {
        // 没有可用的 STA 链路（未配置 / 未连接 / 用户关掉了 WiFi）：
        // 回落到原有的独占 SoftAP 方式。
        network_suspend();

        DualSerial.println("[OTA] Starting AP mode...");

        WiFi.mode(WIFI_AP);
        WiFi.softAP(ap_ssid, ap_password);

        ota_ip = WiFi.softAPIP();

        DualSerial.println("[OTA] AP Started");
        DualSerial.print("[OTA] SSID: ");
        DualSerial.println(ap_ssid);
        DualSerial.print("[OTA] Password: ");
        DualSerial.println(ap_password);
    }

    DualSerial.print("[OTA] IP: ");
    DualSerial.println(ota_ip);

    // 根目录测试。WebServer 的路由表在 stop() 之后仍会保留已注册项，
    // 反复进出 OTA 时不能重复注册，否则 handler 会叠加。
    static bool routes_registered = false;
    if (!routes_registered)
    {
        routes_registered = true;
        server.on("/", []()
                  { server.send(200, "text/plain", "ESP32 OTA Ready\nVisit /update"); });
    }

    // 启动ElegantOTA
    ElegantOTA.begin(&server);

    ElegantOTA.onStart(onOTAStart);
    ElegantOTA.onProgress(onOTAProgress);
    ElegantOTA.onEnd(onOTAEnd);

    server.begin();
    ota_serving = true;

    DualSerial.println("[OTA] HTTP Server Started");
    DualSerial.printf("[OTA] Open browser: http://%s/update\n",
                      ota_ip.toString().c_str());

    HAL::ws2812_set_overlay(new AnimBreathe()); // OTA启动时显示呼吸动画，表示等待上传固件

    // OTA_loop 只在第一次进入 OTA 时创建：重复调用 OTA_begin 不应再起一个任务
    static bool ota_task_started = false;
    if (!ota_task_started)
    {
        ota_task_started = true;
        xTaskCreatePinnedToCore(
            OTA_loop,
            "OTA_loop",
            4096,
            NULL,
            4,
            NULL,
            0);
    }
}