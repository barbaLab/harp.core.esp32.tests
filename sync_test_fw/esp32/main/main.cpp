#include <cstdint>
#include <cstdlib>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <driver/gpio.h>
#include <driver/gptimer.h>

#include <esp_attr.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <sdkconfig.h>

#include <harp_core.h>
#include <harp_synchronizer.h>

#include "bt_log_bridge.h"


#if !CONFIG_IDF_TARGET_ESP32
#error "This scope-characterization app targets the original ESP32 used by ESP32-CAM boards"
#endif

#if defined(HARP_SYNC_USE_FTM) && HARP_SYNC_USE_FTM
#error "This app targets the UART Harp synchronization transport"
#endif

namespace
{
constexpr char kLogTag[] = "scope_cam";

// Receiver-only synchronization input from the supplied ESP32-CAM skeleton.
constexpr uart_port_t kSyncUartPort = UART_NUM_2;
constexpr gpio_num_t kSyncUartRxPin = GPIO_NUM_2;

// Default for the common AI-Thinker ESP32-CAM when microSD is not in use.
// GPIO13 is exposed on the board header and is not part of the camera signal
// set. Change this pin if the target board has different wiring.
constexpr gpio_num_t kDutSecondPin = GPIO_NUM_13;

constexpr bool kEnableHardwareTimestamp = true;
constexpr uint32_t kMarkerPulseWidthUs = 500;

// Leave at zero for the raw measurement. If CH3 has a stable fixed positive
// delay relative to an independently calibrated reference, put that delay here
// so the alarm is advanced by the same amount.
constexpr int32_t kMarkerAdvanceUs = 5;

// The synchronizer can update its offset only shortly before the next whole
// second. Keep retargeting the pending marker until this guard interval.
constexpr int64_t kRetargetStopLeadUs = 100;
constexpr int64_t kMinimumAlarmLeadUs = 30;
constexpr int64_t kMissedAlarmToleranceUs = 100;

// true: poll/yield continuously around the expected clock frame and boundary.
// false: keep the unmodified one-tick polling behavior for comparison.
constexpr bool kTightPollAroundBoundary = true;

constexpr uint32_t kMinimumPreBoundarySpinUs = 4'000;
constexpr uint32_t kTickGuardUs =
    2U * static_cast<uint32_t>(portTICK_PERIOD_MS) * 1'000U;
constexpr uint32_t kPreBoundarySpinUs =
    kTickGuardUs > kMinimumPreBoundarySpinUs
        ? kTickGuardUs
        : kMinimumPreBoundarySpinUs;
constexpr uint32_t kPostBoundarySpinUs = 1'000;

constexpr uint16_t kWhoAmI = 0x0001;
constexpr uint8_t kHwVersionMajor = 1;
constexpr uint8_t kHwVersionMinor = 0;
constexpr uint8_t kFwVersionMajor = 0;
constexpr uint8_t kFwVersionMinor = 1;
constexpr char kDeviceName[] = "ESP32-CAM Scope";
constexpr uint8_t kTag[8] = {'s', 'c', 'o', 'p', 'e', 0, 0, 0};

// ESP-IDF task stack depths are specified in bytes.
constexpr uint32_t kScopeTaskStackBytes = 6'144;
constexpr UBaseType_t kScopeTaskPriority = 16;
#if CONFIG_FREERTOS_UNICORE
constexpr BaseType_t kScopeTaskCore = 0;
#else
constexpr BaseType_t kScopeTaskCore = 1;
#endif

static_assert(kDutSecondPin != kSyncUartRxPin,
              "DUT_SECOND must not share the synchronization RX pin");
static_assert(kDutSecondPin != GPIO_NUM_1 &&
                  kDutSecondPin != GPIO_NUM_3,
              "DUT_SECOND must not share the UART0 Harp transport pins");
static_assert(kDutSecondPin < GPIO_NUM_34,
              "DUT_SECOND must be on an output-capable ESP32 GPIO");

enum class MarkerPhase : uint32_t
{
    Idle,
    WaitingForRise,
    WaitingForFall,
};

struct MarkerState
{
    gptimer_handle_t timer;
    volatile MarkerPhase phase;
    volatile uint64_t armed_harp_us;
    volatile uint64_t armed_system_us;

    // Debugger-visible counters. Do not log them from the timing path.
    volatile uint32_t pulse_count;
    volatile uint32_t alarm_update_count;
    volatile uint32_t missed_alarm_count;
    volatile uint32_t last_irq_lateness_us;
    volatile uint32_t max_irq_lateness_us;
};

DRAM_ATTR MarkerState g_marker = {};

uint64_t next_whole_harp_second(uint64_t harp_us)
{
    return ((harp_us / 1'000'000ULL) + 1ULL) * 1'000'000ULL;
}

bool clock_ready_for_marker()
{
    return HarpCore::is_synced();
}

uint64_t marker_target_system_us(uint64_t whole_harp_us)
{
    uint64_t target_us = HarpCore::harp_to_system_us_64(whole_harp_us);
    if constexpr (kMarkerAdvanceUs > 0)
    {
        target_us -= static_cast<uint32_t>(kMarkerAdvanceUs);
    }
    else if constexpr (kMarkerAdvanceUs < 0)
    {
        target_us += static_cast<uint32_t>(-kMarkerAdvanceUs);
    }
    return target_us;
}

uint64_t absolute_difference(uint64_t first, uint64_t second)
{
    return first >= second ? first - second : second - first;
}

bool IRAM_ATTR marker_alarm_callback(
    gptimer_handle_t timer,
    const gptimer_alarm_event_data_t* event,
    void* user_context)
{
    auto* marker = static_cast<MarkerState*>(user_context);

    if (marker->phase == MarkerPhase::WaitingForRise)
    {
        const uint64_t lateness =
            event->count_value >= event->alarm_value
                ? event->count_value - event->alarm_value
                : 0;
        const uint32_t bounded_lateness =
            lateness > 0xFFFFFFFFULL
                ? 0xFFFFFFFFU
                : static_cast<uint32_t>(lateness);

        marker->last_irq_lateness_us = bounded_lateness;
        if (bounded_lateness > marker->max_irq_lateness_us)
        {
            marker->max_irq_lateness_us = bounded_lateness;
        }

        // CH3 rising edge: the DUT whole-Harp-second measurement point.
        (void)gpio_set_level(kDutSecondPin, 1);
        marker->phase = MarkerPhase::WaitingForFall;

        gptimer_alarm_config_t falling_edge = {};
        falling_edge.alarm_count = event->count_value + kMarkerPulseWidthUs;
        falling_edge.flags.auto_reload_on_alarm = false;
        (void)gptimer_set_alarm_action(timer, &falling_edge);
    }
    else if (marker->phase == MarkerPhase::WaitingForFall)
    {
        (void)gpio_set_level(kDutSecondPin, 0);
        marker->phase = MarkerPhase::Idle;
        marker->pulse_count = marker->pulse_count + 1U;
        (void)gptimer_set_alarm_action(timer, nullptr);
    }

    return false;
}

void initialize_marker()
{
    gpio_config_t marker_gpio = {};
    marker_gpio.pin_bit_mask = 1ULL << kDutSecondPin;
    marker_gpio.mode = GPIO_MODE_OUTPUT;
    marker_gpio.pull_up_en = GPIO_PULLUP_DISABLE;
    marker_gpio.pull_down_en = GPIO_PULLDOWN_DISABLE;
    marker_gpio.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&marker_gpio));
    ESP_ERROR_CHECK(gpio_set_level(kDutSecondPin, 0));

    gptimer_config_t timer_config = {};
    timer_config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timer_config.direction = GPTIMER_COUNT_UP;
    timer_config.resolution_hz = 1'000'000;
    timer_config.intr_priority = 0;
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &g_marker.timer));

    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = marker_alarm_callback;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(
        g_marker.timer, &callbacks, &g_marker));
    ESP_ERROR_CHECK(gptimer_enable(g_marker.timer));
    ESP_ERROR_CHECK(gptimer_start(g_marker.timer));

    ESP_LOGI(kLogTag, "GPTimer initialized for marker generation");

    uint32_t resolution_hz = 0;
    ESP_ERROR_CHECK(gptimer_get_resolution(g_marker.timer, &resolution_hz));
    if (resolution_hz != 1'000'000)
    {
        ESP_LOGW(kLogTag,
                 "GPTimer resolution is %lu Hz, expected 1000000 Hz",
                 static_cast<unsigned long>(resolution_hz));
    }
}

void disable_marker()
{
    (void)gptimer_set_alarm_action(g_marker.timer, nullptr);
    (void)gpio_set_level(kDutSecondPin, 0);
    g_marker.phase = MarkerPhase::Idle;
    g_marker.armed_harp_us = 0;
    g_marker.armed_system_us = 0;
}

bool arm_marker(uint64_t target_harp_us, uint64_t target_system_us)
{
    // Map esp_timer time to GPTimer count. Sampling esp_timer before and after
    // the GPTimer read and using the midpoint reduces API-call skew.
    const int64_t system_before_us = esp_timer_get_time();
    uint64_t timer_count = 0;
    if (gptimer_get_raw_count(g_marker.timer, &timer_count) != ESP_OK)
    {
        return false;
    }
    const int64_t system_after_us = esp_timer_get_time();
    const int64_t system_midpoint_us =
        system_before_us + (system_after_us - system_before_us) / 2;
    const int64_t lead_us =
        static_cast<int64_t>(target_system_us) - system_midpoint_us;
    if (lead_us <= kMinimumAlarmLeadUs)
    {
        return false;
    }

    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count = timer_count + static_cast<uint64_t>(lead_us);
    alarm.flags.auto_reload_on_alarm = false;

    g_marker.phase = MarkerPhase::WaitingForRise;
    g_marker.armed_harp_us = target_harp_us;
    g_marker.armed_system_us = target_system_us;

    const esp_err_t result =
        gptimer_set_alarm_action(g_marker.timer, &alarm);
    if (result != ESP_OK)
    {
        g_marker.phase = MarkerPhase::Idle;
        g_marker.armed_harp_us = 0;
        g_marker.armed_system_us = 0;
        return false;
    }

    g_marker.alarm_update_count = g_marker.alarm_update_count + 1U;
    return true;
}

void service_marker()
{
    if (!clock_ready_for_marker())
    {
        if (g_marker.phase != MarkerPhase::Idle)
        {
            disable_marker();
        }
        return;
    }

    const MarkerPhase phase = g_marker.phase;
    if (phase == MarkerPhase::WaitingForFall)
    {
        // Do not let a clock correction truncate the visible pulse.
        return;
    }

    const int64_t system_now_us = esp_timer_get_time();
    if (phase == MarkerPhase::WaitingForRise &&
        system_now_us >
            static_cast<int64_t>(g_marker.armed_system_us) +
                kMissedAlarmToleranceUs)
    {
        g_marker.missed_alarm_count = g_marker.missed_alarm_count + 1U;
        disable_marker();
        return;
    }

    const uint64_t target_harp_us =
        next_whole_harp_second(HarpCore::harp_time_us_64());
    const uint64_t target_system_us =
        marker_target_system_us(target_harp_us);
    const int64_t lead_us =
        static_cast<int64_t>(target_system_us) - system_now_us;

    if (phase == MarkerPhase::WaitingForRise &&
        target_harp_us != g_marker.armed_harp_us)
    {
        const int64_t old_lead_us =
            static_cast<int64_t>(g_marker.armed_system_us) - system_now_us;
        if (old_lead_us <= kMinimumAlarmLeadUs &&
            old_lead_us >= -kMissedAlarmToleranceUs)
        {
            // The old edge is already committing in hardware. Do not replace
            // it with the following second's edge.
            return;
        }
    }

    const bool target_changed =
        phase == MarkerPhase::Idle ||
        target_harp_us != g_marker.armed_harp_us ||
        absolute_difference(target_system_us, g_marker.armed_system_us) >= 1;

    if (target_changed && lead_us > kRetargetStopLeadUs)
    {
        (void)arm_marker(target_harp_us, target_system_us);
    }
    else if (phase == MarkerPhase::Idle &&
             lead_us <= kMinimumAlarmLeadUs)
    {
        g_marker.missed_alarm_count = g_marker.missed_alarm_count + 1U;
    }
}

bool in_sync_critical_window()
{
    if (!kTightPollAroundBoundary || !HarpCore::is_synced())
    {
        return false;
    }

    const uint32_t subsecond_us = static_cast<uint32_t>(
        HarpCore::harp_time_us_64() % 1'000'000ULL);
    return subsecond_us >= 1'000'000U - kPreBoundarySpinUs ||
           subsecond_us < kPostBoundarySpinUs;
}

void initialize_receiver_synchronizer()
{
    HarpSynchronizer::Config sync_config = {};
    sync_config.uart_id = kSyncUartPort;
    sync_config.sync_rx_gpio = kSyncUartRxPin;
    sync_config.hw_timestamp_enabled = kEnableHardwareTimestamp;
    sync_config.capability_bits = 0;
    sync_config.default_mode_bits = 0;

    HarpSynchronizer& synchronizer = HarpSynchronizer::init(sync_config);
    HarpCore::set_synchronizer(&synchronizer);
}

void scope_task(void* /*argument*/)
{
    // Initialize the synchronization peripherals and GPTimer from the pinned
    // task so their interrupts are allocated on the same CPU as Harp polling.
    initialize_receiver_synchronizer();
    initialize_marker();

    ESP_LOGI(kLogTag,
             "receiver uart=%d rx=%u dut_second=%u spin=%lu us",
             static_cast<int>(kSyncUartPort),
             static_cast<unsigned>(kSyncUartRxPin),
             static_cast<unsigned>(kDutSecondPin),
             static_cast<unsigned long>(kPreBoundarySpinUs));

    while (true)
    {
        HarpCore::instance().run();
        service_marker();

        if (in_sync_critical_window())
        {
            // Poll UART and retarget CH3 promptly after an offset update.
            taskYIELD();
        }
        else
        {
            vTaskDelay(1);
        }
    }
}
} // namespace

extern "C" void app_main(void)
{
    bt_log_init();
    for (int remaining = 10; remaining > 0; --remaining)
    {
        ESP_LOGI(kLogTag, "Starting in %d...", remaining);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_LOGI(kLogTag, "%s", "ESP32-CAM scope characterization start");

    HarpCore::init(
        kWhoAmI,
        kHwVersionMajor,
        kHwVersionMinor,
        kFwVersionMajor,
        kFwVersionMinor,
        kDeviceName,
        kTag);

    const BaseType_t result = xTaskCreatePinnedToCore(
        scope_task,
        "harp_scope_cam",
        kScopeTaskStackBytes,
        nullptr,
        kScopeTaskPriority,
        nullptr,
        kScopeTaskCore);
    if (result != pdPASS)
    {
        ESP_LOGE(kLogTag, "failed to create scope task: %d",
                 static_cast<int>(result));
        abort();
    }

    vTaskDelete(nullptr);
}
