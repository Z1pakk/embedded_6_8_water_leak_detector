# Water leak detector (ESP32-S3)

A battery water leak detector. It sleeps most of the time and wakes every 15 s to check the sensor.
When it finds water it raises an alarm (red LED + buzzer). It keeps statistics and a journal of the
last 16 events. Built with ESP-IDF + FreeRTOS on PlatformIO.

## Wiring

| DRY | DAMP | LEAK |
|---|---|---|
| ![dry](images/img_dry.jpg) | ![damp](images/img_damp.jpg) | ![leak](images/img_leak.jpg) |

![circuit](docs/circuit.svg)

| Part | Pin | ESP32-S3 |
|---|---|---|
| RGB LED (common cathode) | R / G / B | GPIO17 / 16 / 15 |
| Buzzer (passive) | S | GPIO10 |
| Button (to GND) | – | GPIO3 |
| Water sensor | + / S | GPIO4 (power) / GPIO5 (ADC) |
| All `−` | – | GND |

All pins and constants are in [`src/app_config.h`](src/app_config.h).

## Calibration

| Condition | mV |
|---|---|
| Dry | _TODO_ |
| Damp | _TODO_ |
| In water | _TODO_ |
| S wire pulled out | _TODO_ |

Thresholds: **DAMP ≥ 300 mV**, **LEAK ≥ 600 mV**, hysteresis 50 mV, **FAULT > 3000 mV**.
During each read the S pin gets an internal pull-up, so a broken S wire reads near max, which means FAULT.

## States

```mermaid
stateDiagram-v2
    [*] --> DRY
    DRY --> DAMP: ≥ 300
    DAMP --> DRY: < 250
    DRY --> LEAK: ≥ 600
    DAMP --> LEAK: ≥ 600
    LEAK --> LEAK_MEMORY: < 550
    LEAK_MEMORY --> LEAK: ≥ 600
    LEAK_MEMORY --> DRY: short press
    DRY --> FAULT: bad reading
    FAULT --> DRY: 3 good readings
```

| State | LED | Buzzer |
|---|---|---|
| DRY | green blink every 2 s | – |
| DAMP | yellow | – |
| LEAK | red blink | on (short press mutes) |
| LEAK_MEMORY | red steady | – |
| FAULT | blue fast blink | – |

Every state can go to FAULT. Short press: mute / acknowledge / print the report. Long press (≥ 2 s): reset statistics.

## Architecture

| Task | Prio | Job |
|---|---|---|
| `btn_task` | 10 | debounce, short / long press |
| `fsm_task` | 10 | state machine, LED, buzzer, sleep |
| `ws_task` | 5 | sensor every 500 ms, hysteresis, fault |
| `rgb_led` | 3 | colour and blink |
| `log_task` | 2 | journal, statistics, report |

- Sensor and button send events to the FSM through **one queue**.
- The journal gets records through a **log queue**, and leaks through a **counting semaphore**.
- Statistics are behind a **mutex**. The RGB LED state uses a **critical section**.
- The button and FSM have the highest priority, so a press reaches the LED fast. Logging is lowest.
- All tasks, queues and semaphores are **static**.

## Sleep and journal

- Sleeps after **20 s in DRY** with no button press. Wakes on the **15 s timer** or the **button**.
- Timer wake + dry: back to sleep at once. Timer wake + water: full start + alarm. Button wake: full start + report.
- A held button disables button wake-up, so it can't wake the chip again and again.
- Statistics and the 16-event journal live in RTC memory: they survive sleep and are cleared on power-off (magic number).

## Requirements check

| Requirement | Where | How to check |
|---|---|---|
| Read every 500 ms, sensor powered ~10 ms | `main.c` `ws_task`, `water_sensor.c` | log |
| Hysteresis, LEAK → LEAK_MEMORY | `WS_LEVELS`, `fsm.c` | scenario 1 |
| Buzzer mute | `act_buzzer_mute` | scenario 2 |
| FAULT and recovery | `ws_in_range`, `WS_FAULT_RECOVER_COUNT` | scenario 3 |
| Report, reset statistics | `journal.c` | scenario 4 |
| Stuck button | `button.c`, `power.c` | scenario 5 |
| Deep sleep and wake-up | `fsm.c`, `power.c` | scenarios 6, 7 |
| Memory and stacks after 10 min | `print_report` | scenario 8 |
