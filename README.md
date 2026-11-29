# Practical Task 2 — Question 1: Round-Robin Scheduling (Pump-Station Beacon Controller)

FreeRTOS round-robin time-slicing implementation on the **Seeed Studio XIAO ESP32-C3** using ESP-IDF (v5.5.5). Three equal-priority beacon tasks share a single RISC-V core with a **~15 ms** scheduler quantum (`CONFIG_FREERTOS_HZ=67`), driving three status LEDs concurrently while a decoupled Display task updates a 0.91" 128×32 SSD1306 OLED over I2C.

---

## Hardware Pinout

| Signal / Peripheral | XIAO ESP32-C3 Pin | Connection / Notes |
| :--- | :--- | :--- |
| **Red LED (Task A)** | `GPIO3` (D1) | 220 Ω series resistor to GND |
| **Green LED (Task B)** | `GPIO4` (D2) | 220 Ω series resistor to GND |
| **Yellow LED (Task C)** | `GPIO5` (D3) | 220 Ω series resistor to GND |
| **OLED SDA** | `GPIO6` (D4) | SSD1306 128×32 I2C (`0x3C`) |
| **OLED SCL** | `GPIO7` (D5) | SSD1306 128×32 I2C (`0x3C`) |
| **OLED VCC / GND** | `3V3` / `GND` | 3.3 V power supply |

---

## FreeRTOS Configuration & Task Design

* **Tick Rate & Quantum:** `CONFIG_FREERTOS_HZ=67` ($1000 / 67 \approx 14.93\text{ ms}$ per tick) on single-core ESP32-C3 (`CONFIG_FREERTOS_UNICORE=y`) with `configUSE_PREEMPTION=1` and `configUSE_TIME_SLICING=1`.
* **Non-Blocking Timing:** Beacon tasks poll `esp_timer_get_time()` against absolute deadlines instead of calling `vTaskDelay()`, keeping active tasks in the **Ready** state so the tick interrupt rotates them via round-robin time slicing.
* **Decoupled OLED Display:** A dedicated `Display` task (Priority `5`) waits on a FreeRTOS queue (`xQueueSend(..., 0)` from beacon tasks) so I2C writes and UART printing never block or skew LED timing.
* **RAM Evidence Capture:** Blink transitions (`ON`/`OFF`/`DONE`) and context-switch gaps (`> 2 ms`) are recorded in RAM and printed over serial once all beacon tasks finish and call `vTaskDelete(NULL)`.

| Task | LED | Priority | Blink Pattern | Cycles | Expected Finish |
| :--- | :--- | :---: | :--- | :---: | :---: |
| **Task A** | Red (`GPIO3`) | `1` | 200 ms ON / 200 ms OFF | 5 | ~2.0 s |
| **Task B** | Green (`GPIO4`) | `1` | 300 ms ON / 300 ms OFF | 5 | ~3.0 s |
| **Task C** | Yellow (`GPIO5`) | `1` | 100 ms ON / 100 ms OFF | 5 | ~1.0 s |
| **Display** | OLED (`I2C`) | `5` | Queue-driven status display | — | Continuous |

---

## Repository Structure

```text
├── CMakeLists.txt          # Top-level ESP-IDF project configuration
├── sdkconfig               # Saved FreeRTOS tick configuration (CONFIG_FREERTOS_HZ=67)
└── main/
    ├── CMakeLists.txt      # Component dependencies (esp_driver_i2c, esp_driver_gpio, esp_timer)
    └── main.c              # Beacon tasks, Display task, and RAM time-slice logger
