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

#if HARP_SYNC_USE_FTM
#error "This scope app targets the UART Harp synchronization transport"
#endif

namespace
{
constexpr char kLogTag[] = "scope";

enum class ScopeRole : uint8_t
{
    Receiver,
    Repeater,
    Generator,
};

// Change only this line to select the DUT role.
constexpr ScopeRole kScopeRole = ScopeRole::Generator;

// Scope wiring:
//   CH1 -> GPIO18: incoming synchronization signal
//   CH2 -> independent fixture whole-second pulse
//   CH3 -> GPIO16: DUT whole-Harp-second marker generated below
//   CH4 -> GPIO17: DUT synchronization output in Generator/Repeater mode
constexpr uart_port_t kSyncUartPort = UART_NUM_1;
constexpr gpio_num_t kSyncUartRxPin = GPIO_NUM_18;
constexpr gpio_num_t kSyncUartTxPin = GPIO_NUM_17;
constexpr gpio_num_t kDutSecondPin = GPIO_NUM_16;

constexpr bool kEnableHardwareTimestamp = true;
constexpr uint32_t kMarkerPulseWidthUs = 50;

// Leave at zero for raw characterization. After measuring a repeatable fixed
// GPTimer-ISR-to-pad delay, set this to that positive delay to calibrate CH3.
constexpr int32_t kMarkerAdvanceUs = 0;

// The synchronizer can install a new clock offset only about 572 us before the
// following whole second. Continue retargeting the pending GPTimer alarm until
// shortly before the edge.
constexpr int64_t kRetargetStopLeadUs = 100;
constexpr int64_t kMinimumAlarmLeadUs = 30;
constexpr int64_t kMissedAlarmToleranceUs = 100;

// true: keep the core loop runnable around the expected sync frame so CH3 can
// be retargeted before the boundary. false: preserve a plain one-tick loop to
// characterize the application's unmodified polling behavior.
constexpr bool kTightPollAroundBoundary = true;

// Keep HarpCore runnable around the expected packet. The tick-dependent term
// prevents a 100 Hz FreeRTOS tick from sleeping across the whole packet.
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
constexpr char kDeviceName[] = "ESP32-S3 Scope";
constexpr uint8_t kTag[8] = {'s', 'c', 'o', 'p', 'e', 0, 0, 0};

// ESP-IDF task stack sizes are bytes, not vanilla-FreeRTOS words.
constexpr uint32_t kScopeTaskStackBytes = 6144;
constexpr UBaseType_t kScopeTaskPriority = 16;
#if CONFIG_FREERTOS_UNICORE
constexpr BaseType_t kScopeTaskCore = 0;
#else
constexpr BaseType_t kScopeTaskCore = 1;
#endif

static_assert(kDutSecondPin != kSyncUartRxPin,
              "DUT_SECOND must not share the synchronization RX pin");
static_assert(kDutSecondPin != kSyncUartTxPin,
              "DUT_SECOND must not share the synchronization TX pin");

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

    // Debugger-visible run statistics. They are intentionally not logged from
    // the timing path.
    volatile uint32_t pulse_count;
    volatile uint32_t alarm_update_count;
    volatile uint32_t missed_alarm_count;
    volatile uint32_t last_irq_lateness_us;
    volatile uint32_t max_irq_lateness_us;
};

DRAM_ATTR MarkerState g_marker = {};

constexpr uint8_t capability_bits(ScopeRole role)
{
    switch (role)
    {
        case ScopeRole::Receiver:
            return 0;
        case ScopeRole::Repeater:
            return CLOCK_CFG_REP_ABLE_MASK;
        case ScopeRole::Generator:
            return CLOCK_CFG_GEN_ABLE_MASK;
    }
    return 0;
}

constexpr uint8_t default_mode_bits(ScopeRole role)
{
    switch (role)
    {
        case ScopeRole::Receiver:
            return 0;
        case ScopeRole::Repeater:
            return CLOCK_CFG_CLK_REP_MASK;
        case ScopeRole::Generator:
            return CLOCK_CFG_CLK_GEN_MASK;
    }
    return 0;
}

constexpr const char* role_name(ScopeRole role)
{
    switch (role)
    {
        case ScopeRole::Receiver:
            return "receiver";
        case ScopeRole::Repeater:
            return "repeater";
        case ScopeRole::Generator:
            return "generator";
    }
    return "unknown";
}

uint64_t next_whole_harp_second(uint64_t harp_us)
{
    return ((harp_us / 1'000'000ULL) + 1ULL) * 1'000'000ULL;
}

bool clock_ready_for_marker()
{
    // Generator mode is authoritative even if the implementation has not yet
    // reflected that state in HarpSynchronizer::is_synced().
    return kScopeRole == ScopeRole::Generator || HarpCore::is_synced();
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

        uint64_t current_count = event->count_value;
        (void)gptimer_get_raw_count(timer, &current_count);
        gptimer_alarm_config_t falling_edge = {};
        falling_edge.alarm_count = current_count + kMarkerPulseWidthUs;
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
    gpio_config_t gpio_config = {};
    gpio_config.pin_bit_mask = 1ULL << kDutSecondPin;
    gpio_config.mode = GPIO_MODE_OUTPUT;
    gpio_config.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(::gpio_config(&gpio_config));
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
    // Map esp_timer time to GPTimer count. Taking esp_timer before and after
    // the GPTimer capture and using their midpoint reduces API-call skew.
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
        // Never shorten the visible pulse because Harp time crossed a second.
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
            // The old edge is already committing in hardware. Give its ISR a
            // chance to run instead of replacing it with next second's edge.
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
    if (!kTightPollAroundBoundary ||
        kScopeRole == ScopeRole::Generator ||
        !HarpCore::is_synced())
    {
        return false;
    }

    const uint32_t subsecond_us = static_cast<uint32_t>(
        HarpCore::harp_time_us_64() % 1'000'000ULL);
    return subsecond_us >= 1'000'000U - kPreBoundarySpinUs ||
           subsecond_us < kPostBoundarySpinUs;
}

void scope_task(void* /*argument*/)
{
    // GPTimer registers its ISR from this task, so the marker ISR is allocated
    // on the same core as HarpCore polling.
    initialize_marker();

    ESP_LOGI(kLogTag,
             "role=%s uart=%d rx=%u tx=%u dut_second=%u spin=%lu us",
             role_name(kScopeRole),
             static_cast<int>(kSyncUartPort),
             static_cast<unsigned>(kSyncUartRxPin),
             static_cast<unsigned>(kSyncUartTxPin),
             static_cast<unsigned>(kDutSecondPin),
             static_cast<unsigned long>(kPreBoundarySpinUs));

    while (true)
    {
        HarpCore::instance().run();
        service_marker();

        if (in_sync_critical_window())
        {
            // Poll UART and retarget CH3 immediately after any clock update.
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
    HarpCore::init(
        kWhoAmI,
        kHwVersionMajor,
        kHwVersionMinor,
        kFwVersionMajor,
        kFwVersionMinor,
        kDeviceName,
        kTag);

    HarpSynchronizer::Config sync_config = {};
    sync_config.uart_id = kSyncUartPort;
    sync_config.sync_rx_gpio = kSyncUartRxPin;
    sync_config.sync_tx_gpio = kSyncUartTxPin;
    sync_config.hw_timestamp_enabled = kEnableHardwareTimestamp;
    sync_config.capability_bits = capability_bits(kScopeRole);
    sync_config.default_mode_bits = default_mode_bits(kScopeRole);

    HarpSynchronizer& synchronizer = HarpSynchronizer::init(sync_config);
    HarpCore::set_synchronizer(&synchronizer);

    const BaseType_t result = xTaskCreatePinnedToCore(
        scope_task,
        "harp_scope",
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
