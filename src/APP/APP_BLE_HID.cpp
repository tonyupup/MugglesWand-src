#include "APP_BLE_HID.h"

#include "APP_Lumos.h"
#include "BLEKeySequence.h"
#include "HAL/HAL.h"
#include "HAL/WS2812_Animation/AnimFlow.hpp"
#include "Service/BLE.h"
#include "Service/DualPrint.h"
#include "Service/EventBus.h"

#include <Arduino.h>
#include <FastLED.h>
#include <string.h>

namespace
{
    // BLE started automatically for a modal HID mode is released when that
    // mode exits. BLE enabled manually with the `ble` command remains enabled.
    bool s_ble_started_for_hid_mode = false;

    void ensure_ble_for_hid_mode()
    {
        if (!ble_is_enabled())
        {
            ble_toggle();
            s_ble_started_for_hid_mode = ble_is_enabled();
        }
    }

    void release_ble_for_hid_mode()
    {
        if (!s_ble_started_for_hid_mode)
            return;

        s_ble_started_for_hid_mode = false;
        if (ble_is_enabled())
            ble_toggle();
    }
}

// ============================================================================
// 键盘
// ============================================================================

namespace
{

    constexpr uint8_t kKeySequenceQueueLength = 4;

    // The request owns a complete sequence copy. The parser runs in the dedicated
    // task, so the APP event task never waits for key holds or inter-key delays.
    struct KeyboardSequenceRequest
    {
        char sequence[BLE_KEY_SEQUENCE_MAX];
    };

    QueueHandle_t keyboard_sequence_queue = nullptr;

    void copy_sequence(char *destination, size_t capacity, const char *source)
    {
        size_t length = 0;
        while (source[length] != '\0' && length + 1 < capacity)
            ++length;
        memcpy(destination, source, length);
        destination[length] = '\0';
    }

    // Executes one parsed action. Returning false aborts the rest of the sequence,
    // which prevents a disconnected BLE keyboard from replaying stale key events.
    bool execute_key_action(const BLEKeyAction &action, void *context)
    {
        (void)context;

        if (action.consumer_usage != 0)
        {
            // Media keys go through the Consumer Control report and are always
            // a press-release pair, so hold_ms does not apply to them.
            if (!ble_consumer_send(action.consumer_usage))
                return false;
        }
        else if (!ble_keyboard_tap_combo(action.modifiers, action.keycode,
                                         action.hold_ms))
        {
            return false;
        }

        if (action.delay_ms > 0)
            vTaskDelay(pdMS_TO_TICKS(action.delay_ms));
        return true;
    }

    void keyboard_sequence_task(void *parameter)
    {
        (void)parameter;
        KeyboardSequenceRequest request;

        while (true)
        {
            if (!xQueueReceive(keyboard_sequence_queue, &request, portMAX_DELAY))
                continue;

            // Clear a possible key left held by an interrupted previous sequence.
            ble_keyboard_release_all();
            bool completed = BLEKeySequence_parse(
                request.sequence, execute_key_action, nullptr);
            ble_keyboard_release_all();

            if (!completed)
                DualSerial.printf("[Keyboard] Sequence aborted: %s\n",
                                  request.sequence);
        }
    }

} // namespace

void APP_ble_keyboard_init(void)
{
    if (keyboard_sequence_queue != nullptr)
        return;

    keyboard_sequence_queue = xQueueCreate(
        kKeySequenceQueueLength, sizeof(KeyboardSequenceRequest));
    if (keyboard_sequence_queue == nullptr)
    {
        DualSerial.println("[Keyboard] Failed to create sequence queue");
        return;
    }

    xTaskCreatePinnedToCore(
        keyboard_sequence_task,
        "ble_kbd_task",
        4096,
        nullptr,
        1,
        nullptr,
        0);
}

bool APP_ble_keyboard_validate(const char *parameter)
{
    return BLEKeySequence_parse(parameter, nullptr, nullptr);
}

bool APP_ble_keyboard_execute(const char *parameter)
{
    if (parameter == nullptr || parameter[0] == '\0')
        return false;
    if (!APP_ble_keyboard_validate(parameter))
        return false;
    if (!ble_keyboard_is_ready())
    {
        DualSerial.println("[Keyboard] BLE keyboard is not connected");
        return false;
    }
    if (keyboard_sequence_queue == nullptr)
    {
        DualSerial.println("[Keyboard] Sequence task is not initialized");
        return false;
    }

    size_t length = strlen(parameter);
    if (length >= BLE_KEY_SEQUENCE_MAX)
    {
        DualSerial.println("[Keyboard] Sequence is too long");
        return false;
    }

    KeyboardSequenceRequest request = {};
    copy_sequence(request.sequence, sizeof(request.sequence), parameter);
    if (xQueueSend(keyboard_sequence_queue, &request, 0) != pdPASS)
    {
        DualSerial.println("[Keyboard] Sequence queue is full");
        return false;
    }

    HAL::ws2812_start_fx(new AnimFlow(CRGB::White));
    return true;
}

// ============================================================================
// 鼠标
// ============================================================================

namespace
{

    // Maps angular velocity in rad/s to mouse pixels.
    constexpr float kMouseSensitivity = 20.0f;
    constexpr float kMouseDeadzone = 0.05f;

    // Mouse mode receives angular velocity through IMU mux 3.
    bool mouse_mode = false;

} // namespace

void APP_ble_mouse_mode_enter(void)
{
    if (mouse_mode)
        return;

    ensure_ble_for_hid_mode();
    mouse_mode = true;
    APP_Lumos_on(CRGB::Blue); // Blue indicates mouse mode.
    DualSerial.println("[APP] Mouse mode enabled");
    EventBus::publish(EVENT_IMU_SET_MUX, 3);
}

void APP_ble_mouse_mode_exit(void)
{
    if (!mouse_mode)
        return;

    mouse_mode = false;
    APP_Lumos_off();
    DualSerial.println("[APP] Mouse mode disabled");
    EventBus::publish(EVENT_IMU_SET_MUX, 2);
    release_ble_for_hid_mode();
}

bool APP_ble_mouse_in_mode(void)
{
    return mouse_mode;
}

bool APP_ble_mouse_execute(const char *parameter)
{
    (void)parameter; // Mouse mode has no gesture-mapping parameter.
    APP_ble_mouse_mode_enter();
    return true;
}

void APP_ble_mouse_move(float gx_rad, float gz_rad)
{
    if (fabsf(gx_rad) < kMouseDeadzone)
        gx_rad = 0.0f;
    if (fabsf(gz_rad) < kMouseDeadzone)
        gz_rad = 0.0f;

    int8_t dx = (int8_t)constrain(
        (int32_t)(gx_rad * kMouseSensitivity), -127L, 127L);
    int8_t dy = (int8_t)constrain(
        (int32_t)(-gz_rad * kMouseSensitivity), -127L, 127L);

    // Avoid sending empty mouse reports while the wand is nearly stationary.
    if (dx == 0 && dy == 0)
        return;

    ble_mouse_move(dx, dy);
}

// ============================================================================
// 音量旋钮
// ============================================================================

namespace
{

    constexpr float kVolumeEmaAlpha = 0.2f;
    constexpr float kVolumeStepAngle = 1.5f;
    constexpr float kVolumeDeadzone = 0.0001f;
    constexpr uint32_t kVolumeSendIntervalMs = 100;

    // Prevents oscillation around a step threshold when rotation changes direction.
    constexpr float kVolumeHysteresis = 0.0003f;

    // 静置自动退出：进入音量模式后，若连续这么久没有任何一次有效的
    // 步进输出，就自动回到手势识别模式。
    // 旋钮模式只需要"调音量那几秒"，长时间挂在 mux 4 会一直占用 IMU 数据流，
    // 手势识别也跟着停摆。给一个足够宽松的窗口，避免调音途中被踢出。
    constexpr uint32_t kVolumeIdleExitMs = 20000;

    // Volume mode receives corrected absolute angle through IMU mux 4.
    bool volume_mode = false;

    // volume app（仅 MQTT）专用：true 时仍计算步进并发布 EVENT_VOLUME_STEP，
    // 但不向 BLE HID 发送媒体键，用于没有连接蓝牙主机、只发 MQTT 的场景。
    bool volume_ble_muted = false;

    // 最近一次产生步进的时刻，用于静置自动退出
    uint32_t volume_last_step_ms = 0;

} // namespace

static void volume_mode_enter_internal(bool require_ble)
{
    if (volume_mode)
        return;

    if (require_ble)
        ensure_ble_for_hid_mode();
    volume_mode = true;
    volume_last_step_ms = millis();
    APP_Lumos_on(CRGB::Red); // Red indicates volume mode.
    DualSerial.println("[APP] Volume mode enabled");
    EventBus::publish(EVENT_IMU_SET_MUX, 4);
}

void APP_ble_volume_mode_enter(void)
{
    volume_mode_enter_internal(true);
}

void APP_ble_volume_mode_enter_mqtt_only(void)
{
    volume_mode_enter_internal(false);
    volume_ble_muted = true;
    DualSerial.println("[APP] Volume mode (MQTT only, BLE HID muted)");
}

void APP_ble_volume_mode_exit(void)
{
    if (!volume_mode)
        return;

    volume_mode = false;
    volume_ble_muted = false;
    APP_Lumos_off();
    DualSerial.println("[APP] Volume mode disabled");
    EventBus::publish(EVENT_IMU_SET_MUX, 2);
    release_ble_for_hid_mode();
}

bool APP_ble_volume_toggle(void)
{
    if (volume_mode)
    {
        APP_ble_volume_mode_exit();
        DualSerial.println("[APP] Volume mode toggled off");
        return false;
    }

    APP_ble_volume_mode_enter();
    DualSerial.println("[APP] Volume mode toggled on");
    return true;
}

bool APP_ble_volume_in_mode(void)
{
    return volume_mode;
}

bool APP_ble_volume_ble_muted(void)
{
    return volume_ble_muted;
}

bool APP_ble_knob_execute(const char *parameter)
{
    (void)parameter; // Volume knob mode has no gesture-mapping parameter.

    // 同一个手势重复触发即退出：进入音量模式的手势再甩一次就关掉，
    // 这是除按钮之外最自然的退出方式（不需要额外记忆其它手势）。
    APP_ble_volume_toggle();
    return true;
}

void APP_ble_volume_knob(float angle_deg)
{
    // State is shared across 100 Hz calls to convert incremental rotation into
    // discrete volume steps.
    static float last_raw_angle = 0.0f;
    static bool initialized = false;
    static float smooth_delta = 0.0f;
    static float accumulator = 0.0f;
    static uint32_t last_send_ms = 0;

    uint32_t now_ms = millis();

    if (!initialized)
    {
        last_raw_angle = angle_deg;
        smooth_delta = 0.0f;
        accumulator = 0.0f;
        last_send_ms = now_ms;
        volume_last_step_ms = now_ms;
        initialized = true;
        return;
    }

    // 静置自动退出：长时间没有有效步进就回到手势识别。
    // 放在幅度判断之前，保证完全静止时也能按时退出。
    if (now_ms - volume_last_step_ms >= kVolumeIdleExitMs)
    {
        DualSerial.printf("[APP] Volume mode idle for %us, auto exit\n",
                          (unsigned)((now_ms - volume_last_step_ms) / 1000));
        APP_ble_volume_mode_exit();
        return;
    }

    // Unwrap the circular angle before filtering. Calculating this delta from
    // the absolute angle avoids a false 358-degree jump across +/-180 degrees.
    float raw_delta = angle_deg - last_raw_angle;
    if (raw_delta > 180.0f)
        raw_delta -= 360.0f;
    else if (raw_delta < -180.0f)
        raw_delta += 360.0f;
    last_raw_angle = angle_deg;

    // Reject physically impossible jumps caused by transient sensor failures.
    if (raw_delta > 30.0f || raw_delta < -30.0f)
        return;

    smooth_delta = kVolumeEmaAlpha * raw_delta +
                   (1.0f - kVolumeEmaAlpha) * smooth_delta;

    if (fabsf(smooth_delta) < kVolumeDeadzone)
        smooth_delta = 0.0f;

    // 有实际旋转动作就刷新静置计时，避免正在调音量时被超时踢出
    if (fabsf(raw_delta) > kVolumeDeadzone)
        volume_last_step_ms = now_ms;

    accumulator += smooth_delta;
    if ((now_ms - last_send_ms) < kVolumeSendIntervalMs)
        return;

    // 只做"转了几格"的判定，不再直接调用 ble_consumer_send：
    // 发送通道由 EVENT_VOLUME_STEP 的订阅者决定。这样未连接蓝牙时，
    // 步进结果依旧可以流向 MQTT（见 APP_HomeAssistant）。
    int32_t steps = 0;
    while (accumulator >= kVolumeStepAngle)
    {
        accumulator -= kVolumeStepAngle;
        ++steps;
    }

    while (accumulator <= -kVolumeStepAngle)
    {
        accumulator += kVolumeStepAngle;
        --steps;
    }

    if (steps == 0)
        return;

    last_send_ms = now_ms;
    if (accumulator > -kVolumeHysteresis &&
        accumulator < kVolumeHysteresis)
    {
        accumulator = 0.0f;
    }

    EventBus::publish(EVENT_VOLUME_STEP,
                      EventParam((int32_t)steps),
                      EventParam(angle_deg));
}

void APP_ble_volume_apply_steps(int32_t steps)
{
    if (steps == 0 || volume_ble_muted)
        return;

    // 快速旋转时 steps 可能一次超过 1 格：逐格发送，主机端才会逐级调整音量。
    // steps 已被 kVolumeStepAngle 整除得到，实际取值范围很小，这里加个上限防御。
    const int32_t count = steps > 0 ? steps : -steps;
    const uint16_t usage = steps > 0 ? MEDIA_VOLUME_UP : MEDIA_VOLUME_DOWN;

    for (int32_t i = 0; i < count && i < 8; ++i)
        ble_consumer_send(usage);
}
