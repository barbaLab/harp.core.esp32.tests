# ESP32-CAM Harp receiver scope-characterization app

This package is a receiver-only replacement for the supplied ESP32-CAM
`main.cpp`. It keeps the Harp transport on UART0 and receives the Harp
synchronization clock on UART2 / GPIO2. A 50 us `DUT_SECOND` pulse is emitted
on GPIO13 at every whole Harp second once synchronization has been acquired.

The pending marker alarm is recalculated after every `HarpCore::run()` call.
This matters because a newly received synchronization packet changes the
Harp-to-system offset only shortly before the whole-second boundary.

## Default pin assignment

| Scope channel | ESP32-CAM signal | GPIO | Purpose |
|---|---|---:|---|
| CH1 | Harp clock input | 2 | Decode the six-byte synchronization packet |
| CH2 | Independent fixture pulse | fixture | True whole-second reference |
| CH3 | `DUT_SECOND` | 13 | DUT whole-Harp-second marker |

There is no CH4 clock-output measurement because this target is receiver-only.

The GPIO13 default assumes the common AI-Thinker ESP32-CAM and that microSD is
not being used. GPIO13 is shared with the board's microSD interface on common
ESP32-CAM layouts. Change `kDutSecondPin` if the board differs or SD is needed.
Avoid GPIO4 for precision work when it drives the onboard flash LED, because
the LED circuit adds load to the marker edge.

GPIO2 is an ESP32 strapping pin. Normal flash boot ignores its level when
GPIO0 is high, but serial download mode requires GPIO2 to be floating or low.
If an idle-high Harp source prevents flashing, disconnect it while entering the
bootloader and reconnect it after reset.

## Scope setup

Configure the scope UART decoder for:

```text
100000 baud
8 data bits
no parity
1 stop bit
```

The protocol timing reference is the **start bit of byte 5**, the final byte of
the four-byte seconds value.

Receiver phase error:

```text
RX error = CH3 rising edge - (CH1 final-byte start + 672 us)
```

A positive result means the ESP32-CAM marker is late.

Discard the first synchronization interval when collecting statistics. Before
the first valid packet, the task does not yet know where the critical boundary
window is; the following intervals use tight polling around the expected frame.

## Marker calibration

The source defaults to:

```cpp
constexpr int32_t kMarkerAdvanceUs = 0;
```

Therefore CH3 initially includes the fixed GPTimer interrupt and GPIO-write
latency. Measure that raw bias against the independent fixture. If CH3 is
repeatably late by, for example, 3 us, set:

```cpp
constexpr int32_t kMarkerAdvanceUs = 3;
```

Keep both raw and calibrated results in the characterization report.

## Polling comparison

The default is:

```cpp
constexpr bool kTightPollAroundBoundary = true;
```

With `true`, the task yields rather than sleeping for approximately 4 ms before
and 1 ms after each expected whole-second boundary. This lets it parse the UART
frame and retarget CH3 immediately after the synchronizer updates the offset.

Run a second characterization with this set to `false`. That preserves the
plain one-tick polling behavior and shows how much error is due to normal task
scheduling rather than the hardware timestamp path.

## Integrating the files

Replace the application's `main.cpp` with `main/main.cpp`.

If the existing component declaration already names Harp dependencies, merge
the GPIO, GPTimer, and esp_timer components into it rather than replacing the
full declaration:

```cmake
idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_gptimer esp_timer
                  <existing-harp-components>
)
```

The supplied project configuration was generated with ESP-IDF 6.1.0. Two
configuration options are included:

- `sdkconfig.scope` is the supplied generated `sdkconfig`, modified directly for
  this characterization build.
- `sdkconfig.scope.defaults` contains only the recommended additions, for use
  after the project's normal defaults.

The changes put the GPTimer interrupt path and GPIO control function in IRAM,
allow the GPTimer callback to update its next alarm safely during cache-off
periods, and compile out the synchronizer's per-byte debug logging.

For the simplest temporary test build:

```sh
cp sdkconfig.scope sdkconfig
idf.py reconfigure
idf.py build
idf.py flash
```

Alternatively apply `sdkconfig.scope.patch` to the existing generated config.
After the test, restore the normal project configuration.

## Debugger-visible counters

Inspect these without adding logs to the timing path:

```text
g_marker.pulse_count
g_marker.alarm_update_count
g_marker.missed_alarm_count
g_marker.last_irq_lateness_us
g_marker.max_irq_lateness_us
```

`last_irq_lateness_us` measures GPTimer callback lateness relative to the alarm
count. It does not include the following GPIO call or pad propagation, so the
oscilloscope remains the authority for the full CH3 timing error.

## Measurement hygiene

- Do not use microSD while GPIO13 is the marker.
- Keep debug logging disabled during captures.
- Do not halt on breakpoints during statistical runs.
- Capture idle and stressed runs separately.
- Use a short ground spring on the scope probe where possible.
