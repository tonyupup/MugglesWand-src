#include "APP.h"
#include "APP_Lumos.h"
#include "APP_BLE_HID.h"
#include "APP_HomeAssistant.h"
#include "APP_EspNow.h"
#include "APP_POV.h"
#include "GestureBinding.h"
#include "OPT_WandHeater.h"
#include "Service/DualPrint.h"
#include "Service/EventBus.h"

#include <ctype.h>
#include <string.h>

QueueHandle_t app_queue = NULL;

namespace
{

    // 退出所有已激活的模态，回到手势识别（mux 2）。
    // 按键单击和 `mode off` 共用这一份实现，避免两处状态判断漂移。
    bool exit_all_modes(void)
    {
        bool any = false;

        if (APP_ble_mouse_in_mode())
        {
            APP_ble_mouse_mode_exit();
            any = true;
        }
        if (APP_ble_volume_in_mode())
        {
            APP_ble_volume_mode_exit();
            any = true;
        }
        if (APP_POV_in_mode())
        {
            APP_POV_mode_exit();
            any = true;
        }

        return any;
    }

    void print_mode_usage(void)
    {
        DualSerial.println("Modes:");
        DualSerial.println("  mode            - Show active modes");
        DualSerial.println("  mode off        - Exit all modes (same as single click)");
        DualSerial.println("  mode volume     - Enter volume knob mode (BLE + MQTT)");
        DualSerial.println("  mode mqtt       - Enter volume knob mode (MQTT only, BLE HID muted)");
        DualSerial.println("  mode mouse      - Enter mouse mode");
        DualSerial.println("  mode pov        - Enter POV mode");
    }

    void print_active_modes(void)
    {
        bool any = false;

        if (APP_ble_mouse_in_mode())
        {
            DualSerial.println("  mouse  : on");
            any = true;
        }
        if (APP_ble_volume_in_mode())
        {
            DualSerial.printf("  volume : on%s\n",
                              APP_ble_volume_ble_muted() ? " (MQTT only)" : "");
            any = true;
        }
        if (APP_POV_in_mode())
        {
            DualSerial.println("  pov    : on");
            any = true;
        }

        if (!any)
            DualSerial.println("  (none, gesture recognition active)");
    }

} // namespace

static void app_task(void *pvParameters)
{
    SystemEvent event;

    while (1)
    {
        if (xQueueReceive(app_queue, &event, portMAX_DELAY))
        {
            switch (event.id)
            {
            case EVENT_GESTURE_DETECTED:
                APP_binding_execute(event.param1.i32);
                break;

            case EVENT_BTN_SHORT_PRESS:
                if (1 == event.param1.i32)
                {
                    // 单击退出当前所有开启的模式（与各模块的模式状态保持一致）
                    exit_all_modes();
                }
                break;

            case EVENT_IMU_DATA_UPDATED:
                // 数据语义由各模式的 mux 决定：3=角速度 / 4=修正角度 / 5=线性加速度
                if (APP_ble_mouse_in_mode())
                {
                    APP_ble_mouse_move(event.param1.f32, event.param2.f32);
                }
                if (APP_ble_volume_in_mode())
                {
                    APP_ble_volume_knob(event.param1.f32);
                }
                if (APP_POV_in_mode())
                {
                    // 剔除重力后的 X-Z 平面线性加速度 (单位 g)，挥动超阈值即触发光绘
                    APP_POV_on_imu_data(event.param1.f32, event.param2.f32);
                }
                break;

            case EVENT_VOLUME_STEP:
                // 音量旋钮步进：BLE 与 MQTT 都订阅该事件，各自判断能否发出。
                // BLE 未连接时 ble_consumer_send 自己失败返回，不影响 MQTT 通道。
                APP_ble_volume_apply_steps(event.param1.i32);
                APP_HomeAssistant_volume_feed(event.param1.i32, event.param2.f32);
                break;

            case EVENT_POV_SET:
                // 参数设置事件：修改下一次光绘触发时的图案/方向
                // param1: 图案索引, param2: reverse (0/1)
                APP_POV_set_params((uint8_t)event.param1.i32, event.param2.i32 != 0);
                break;

            case EVENT_MAP_CHANGED:
                // 映射变化后按需补启 ESP-NOW（不会自动关闭）
                APP_espnow_sync();
                break;

            default:
                break;
            }
        }
    }
}

void APP_init()
{
    app_queue = xQueueCreate(16, sizeof(SystemEvent)); // 深度16，容纳高频鼠标数据
    EventBus::subscribe(EVENT_GESTURE_DETECTED, app_queue);
    EventBus::subscribe(EVENT_BTN_SHORT_PRESS, app_queue);
    EventBus::subscribe(EVENT_IMU_DATA_UPDATED, app_queue);
    EventBus::subscribe(EVENT_VOLUME_STEP, app_queue);
    EventBus::subscribe(EVENT_POV_SET, app_queue);
    EventBus::subscribe(EVENT_MAP_CHANGED, app_queue);

    APP_espnow_init();
    APP_ble_keyboard_init();
    APP_HomeAssistant_init();
    OPT_WandHeater_init(); // 可选模块：灯带加热助手（OPT = Optional），编译开关见 OPT_WandHeater.h

    xTaskCreatePinnedToCore(
        app_task,
        "app_task",
        4096,
        NULL,
        2,
        NULL,
        1);
}

void APP_mode_console(const char *args)
{
    const char *cursor = args == nullptr ? "" : args;
    while (*cursor == ' ' || *cursor == '\t')
        ++cursor;

    // 无参数：列出当前激活的模式
    if (*cursor == '\0' || *cursor == '\r' || *cursor == '\n')
    {
        print_active_modes();
        return;
    }

    char word[16] = {};
    size_t length = 0;
    while (cursor[length] != '\0' && !isspace((unsigned char)cursor[length]) &&
           length + 1 < sizeof(word))
    {
        word[length] = (char)tolower((unsigned char)cursor[length]);
        ++length;
    }
    word[length] = '\0';

    if (strcmp(word, "off") == 0)
    {
        if (exit_all_modes())
            DualSerial.println("[APP] All modes cleared");
        else
            DualSerial.println("[APP] No active mode");
        return;
    }

    if (strcmp(word, "volume") == 0)
    {
        exit_all_modes();
        APP_ble_volume_mode_enter();
        return;
    }

    if (strcmp(word, "mqtt") == 0)
    {
        exit_all_modes();
        APP_ble_volume_mode_enter_mqtt_only();
        return;
    }

    if (strcmp(word, "mouse") == 0)
    {
        exit_all_modes();
        APP_ble_mouse_mode_enter();
        return;
    }

    if (strcmp(word, "pov") == 0)
    {
        exit_all_modes();
        APP_POV_mode_enter();
        return;
    }

    DualSerial.printf("Unknown mode: %s\n", word);
    print_mode_usage();
}
