# ED_SNS_RCWL1670 - Ultrasonic Distance Sensor Library for ESP-IDF

**Version:** 1.0.0
**Author:** Emanuele Dolis (emanuele.dolis@gmail.com)
**Target:** ESP32 (ESP-IDF v5.5)
**Sensor:** RCWL-1670 Waterproof Ultrasonic Ranging Module

---

## 📖 Overview

`ED_SNS_RCWL1670` is a robust C++ driver for the RCWL-1670 ultrasonic distance sensor, designed for the ESP-IDF framework. It provides a clean, object‑oriented API for single‑sensor management with advanced features like configurable timing, automatic retries, debug logging, and a built‑in Kalman filter for noise reduction – making it ideal for water level monitoring and other precision ranging applications.

The library is **software‑compatible with HC‑SR04** and has been tested on ESP32‑C6.

---

## ✨ Features

- **Single‑sensor management** with configurable TRIG and ECHO pins
- **Adjustable distance range** (default: 5–400 cm)
- **Retry mechanism** for unreliable readings (configurable attempts)
- **Fine‑tune parameter** to adapt echo timeout (50–300 range)
- **Debug mode** for monitoring echo pulse duration
- **Built‑in Kalman filter** for noise reduction and signal smoothing
- **Proper resource cleanup** – GPIOs released on destruction
- **Lightweight** – minimal dependencies (driver, esp_timer)

---

## 🔌 Hardware Specifications

| Parameter | Value |
|-----------|-------|
| **Model** | RCWL-1670 |
| **Working Voltage** | 3–5.5V |
| **Working Current** | 6mA |
| **Standby Current** | 3.5µA @ 5V / 1.5µA @ 3.3V |
| **Blind Area** | 2 cm |
| **Maximum Range** | 400 cm (typical) |
| **Measurement Cycle** | 50 ms minimum |
| **Working Frequency** | 40 kHz |
| **Detection Angle** | ±15° (typical) |
| **Accuracy** | ±1 cm + 1% |
| **Software Compatible** | HC‑SR04 |
| **ECHO Logic Level** | **3.3V** (onboard regulator) |

### Pin Definition

| Pin | Label | Description |
|-----|-------|-------------|
| 1 | VCC | 3–5V power supply |
| 2 | TX | ECHO – returns distance signal (output) |
| 3 | RX | TRIG – trigger signal (input) |
| 4 | GND | Ground |

> **⚠️ Note:** Pins 2 and 3 are reversed compared to HC‑SR04!

---

## 🔧 Wiring Guide

### Direct Connection – No Voltage Divider Required

**Important:** The RCWL‑1670 module has an **onboard 3.3V voltage regulator** that powers the internal microcontroller.
The **ECHO output is always 3.3V logic**, regardless of whether VCC is 3.3V or 5V.

This means you can connect ECHO **directly** to the ESP32 GPIO **without any voltage divider**.

| RCWL-1670 | ESP32 |
|-----------|-------|
| VCC | 3.3V or 5V |
| GND | GND |
| TRIG (RX) | GPIO (e.g., 6) |
| ECHO (TX) | GPIO (e.g., 7) – **direct connection** |

> **✅ Verified:** Both 3.3V and 5V supplies produce a 3.3V logic level on ECHO, safe for ESP32 GPIOs. No resistors needed.

---

## 📦 Component Structure

```
components/
└── ED_SNS_RCWL1670/
    ├── CMakeLists.txt
    ├── ED_SNS_RCWL1670.hpp
    └── ED_SNS_RCWL1670.cpp
```

**CMakeLists.txt:**
```cmake
idf_component_register(
    SRCS "ED_SNS_RCWL1670.cpp"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer
)
```

---

## 📚 API Reference

### Class: `ed_sns::RCWL1670`

#### Constructor
```cpp
RCWL1670(gpio_num_t trig_pin, gpio_num_t echo_pin,
         uint16_t min_dist = 5, uint16_t max_dist = 400,
         uint8_t max_retry = 2, uint16_t fine_tune = 200,
         bool debug = false);
```

| Parameter | Description | Default |
|-----------|-------------|---------|
| `trig_pin` | GPIO for TRIG (output) | – |
| `echo_pin` | GPIO for ECHO (input) | – |
| `min_dist` | Minimum measurable distance (cm) | 5 |
| `max_dist` | Maximum measurable distance (cm) | 400 |
| `max_retry` | Number of retry attempts on failure | 2 |
| `fine_tune` | Echo timeout adjustment (50–300) | 200 |
| `debug` | Enable debug logging | false |

#### Methods

##### `esp_err_t init()`
Initialises GPIO pins and internal state.

**Returns:** `ESP_OK` on success, else error code.

---

##### `esp_err_t measure(uint16_t &distance)`
Performs a single raw distance measurement.

**Parameters:**
- `distance` – Output: measured distance in cm (0 on error)

**Returns:** `ESP_OK` if valid reading, `ESP_FAIL` otherwise.

---

##### `esp_err_t measure_filtered(float &filtered)`
Performs a measurement and applies the Kalman filter for noise reduction.

**Parameters:**
- `filtered` – Output: filtered distance in cm

**Returns:** `ESP_OK` if valid reading, `ESP_FAIL` otherwise.

---

##### `void reset_filter()`
Resets the internal Kalman filter state.

---

##### `void set_debug(bool enable)`
Enables or disables debug logging.

---

##### `Config get_config() const`
Returns the current configuration.

**Config struct:**
```cpp
struct Config {
    gpio_num_t trig_pin;
    gpio_num_t echo_pin;
    uint16_t   min_dist;
    uint16_t   max_dist;
    uint8_t    max_retry;
    uint16_t   fine_tune;
    bool       debug;
};
```

---

## 🧮 Kalman Filter Explained

### Why a Kalman Filter?

Ultrasonic sensors are susceptible to various noise sources:
- **Environmental noise** – wind, temperature variations, humidity
- **Surface irregularities** – ripples on water, rough surfaces
- **Electrical interference** – from motors, power supplies
- **Multi‑path reflections** – echoes bouncing off walls

The Kalman filter is a recursive algorithm that estimates the true state of a system from noisy measurements. It is widely used to reduce uncertainty in water level measurements.

### How It Works

The filter operates in two steps:

```mermaid
flowchart TD
    A[Start] --> B[Prediction Step]
    B --> C[Estimate current state based on previous]
    C --> D[Update Step]
    D --> E[Combine prediction with new measurement]
    E --> F[Output filtered value]
    F --> B
```

**1. Prediction:**
The filter predicts the current state based on the previous estimate and a process model.

**2. Update:**
When a new measurement arrives, the filter combines it with the prediction, weighted by their respective uncertainties (covariances).

### Kalman Gain

The **Kalman gain** determines how much the filter trusts the new measurement versus the prediction:

```mermaid
flowchart LR
    A[Kalman Gain K] --> B{K near 1}
    A --> C{K near 0}
    B --> D[Trust measurement more]
    C --> E[Trust prediction more]
```

- **K ≈ 1** → measurement is very reliable, filter responds quickly
- **K ≈ 0** → measurement is noisy, filter smooths aggressively

### Tuning Parameters

The library exposes two tuning parameters in the constructor:

| Parameter | Description | Effect |
|-----------|-------------|--------|
| `kf_q_` | Process noise covariance | Higher = faster response to real changes |
| `kf_r_` | Measurement noise covariance | Higher = smoother output, more lag |

**Default values:** `kf_q_ = 0.01`, `kf_r_ = 0.1`

### Typical Use Case: Water Level Monitoring

When monitoring water levels in a tank, the Kalman filter:

- Smooths out ripple‑induced noise
- Reduces spikes from temporary reflections
- Provides stable readings for automation (pump control, alerts)

---

## 💻 Example: Full Feature Test

```cpp
/**
 * @file main.cpp
 * @brief RCWL1670 ultrasonic sensor library test
 *
 * @author Emanuele Dolis (emanuele.dolis@gmail.com)
 * @version GIT_VERSION: v1.1.3-2-g1ca6c6c-dirty
 * @date 2026-05-15
 * @submodules-start
 * @submodules-end
 */

#define CONFIG_IDF_TARGET_ESP32C6
#include "ed_board.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "ED_SNS_RCWL1670.hpp"

static const char *TAG = "MAIN";

// Tank geometry – distance from sensor to bottom (cm)
#define TANK_HEIGHT  200.0f

// Sensor pins (direct 3.3V connection – no voltage divider)
#define TRIG_PIN     GPIO_NUM_6
#define ECHO_PIN     GPIO_NUM_7

// Sensor parameters
#define MIN_DIST     5
#define MAX_DIST     400
#define MAX_RETRY    2
#define FINE_TUNE    200
#define DEBUG_EN     false   // Disable debug to suppress timeout warnings

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "=== RCWL1670 Full Feature Test ===");

    // Create sensor instance
    ed_sns::RCWL1670 sensor(TRIG_PIN, ECHO_PIN,
                            MIN_DIST, MAX_DIST,
                            MAX_RETRY, FINE_TUNE,
                            DEBUG_EN);

    // Initialise GPIOs
    esp_err_t ret = sensor.init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Sensor init failed (err=0x%x)", ret);
        return;
    }
    ESP_LOGI(TAG, "Sensor initialised successfully");

    // Display configuration
    auto cfg = sensor.get_config();
    ESP_LOGI(TAG, "Configuration:");
    ESP_LOGI(TAG, "  TRIG pin : %d", cfg.trig_pin);
    ESP_LOGI(TAG, "  ECHO pin : %d", cfg.echo_pin);
    ESP_LOGI(TAG, "  Min dist : %u cm", cfg.min_dist);
    ESP_LOGI(TAG, "  Max dist : %u cm", cfg.max_dist);
    ESP_LOGI(TAG, "  Max retry: %u", cfg.max_retry);
    ESP_LOGI(TAG, "  Fine tune: %u", cfg.fine_tune);
    ESP_LOGI(TAG, "  Debug    : %s", cfg.debug ? "ON" : "OFF");

    // Reset Kalman filter
    sensor.reset_filter();
    ESP_LOGI(TAG, "Kalman filter reset");

    uint16_t raw_dist = 0;
    float    filtered_dist = 0.0f;
    float    water_level = 0.0f;
    int      percentage = 0;
    int      cycle = 0;

    while (1) {
        cycle++;
        ESP_LOGI(TAG, "--- Cycle %d ---", cycle);

        // Raw measurement (without filter)
        ret = sensor.measure(raw_dist);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Raw distance : %3u cm", raw_dist);
        } else {
            ESP_LOGW(TAG, "Raw measurement failed");
        }

        // Filtered measurement (with Kalman)
        ret = sensor.measure_filtered(filtered_dist);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Filtered dist: %5.1f cm", filtered_dist);

            // Calculate water level and percentage
            water_level = TANK_HEIGHT - filtered_dist;
            if (water_level < 0.0f)   water_level = 0.0f;
            if (water_level > TANK_HEIGHT) water_level = TANK_HEIGHT;
            percentage = (int)((water_level / TANK_HEIGHT) * 100.0f);

            ESP_LOGI(TAG, "Water level : %5.1f cm from bottom", water_level);
            ESP_LOGI(TAG, "Fill        : %3d %%", percentage);

            // Alerts
            if (percentage <= 20) {
                ESP_LOGW(TAG, "⚠️  LOW WATER LEVEL (<= 20%%)");
            } else if (percentage >= 95) {
                ESP_LOGW(TAG, "⚠️  TANK NEARLY FULL (>= 95%%)");
            }
        } else {
            ESP_LOGW(TAG, "Filtered measurement failed");
        }

        // Toggle debug every 10 cycles (demonstrates set_debug)
        if (cycle % 10 == 0) {
            bool new_debug = !sensor.get_config().debug;
            sensor.set_debug(new_debug);
            ESP_LOGI(TAG, "Debug toggled to %s", new_debug ? "ON" : "OFF");
        }

        // Reset filter every 30 cycles (demonstrates reset_filter)
        if (cycle % 30 == 0) {
            sensor.reset_filter();
            ESP_LOGI(TAG, "Kalman filter reset (periodic)");
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
```

---

## 🔧 Tuning Guidelines

### `fine_tune` (Echo Timeout Adjustment)

> **Valid range:** 50–300

| Value | Effect |
|-------|--------|
| **Lower** | Faster timeout – use if sensor responds quickly |
| **Higher** | Longer timeout – use if readings are unstable |
| **Default** | 200 (works for most applications) |

### `max_retry`

| Value | Effect |
|-------|--------|
| **0** | No retries – fastest but least reliable |
| **2** (default) | Good balance for most environments |
| **Higher** | More reliable in noisy environments, but slower |

### Kalman Filter

| Parameter | Effect |
|-----------|--------|
| **`kf_q_` ↑** | Faster response to real changes |
| **`kf_q_` ↓** | Slower response, smoother output |
| **`kf_r_` ↑** | Smoother output, more lag |
| **`kf_r_` ↓** | Faster response, noisier output |

> **💡 Tip:** For water level monitoring, start with defaults (`kf_q_ = 0.01`, `kf_r_ = 0.1`) and adjust based on observed ripple/noise levels.

---

## 🧪 Debugging

### Enable Debug Mode

```cpp
sensor.set_debug(true);
```

Debug output includes echo pulse duration in microseconds, helping you diagnose timing issues.

### Common Issues & Solutions

| Issue | Likely Cause | Solution |
|-------|--------------|----------|
| **Timeout warnings** | Occasional missed echo | Normal with retries; disable debug or increase `fine_tune` |
| **No readings** | Power or wiring issue | Check VCC (3–5.5V), GND, and pin connections |
| **Unstable readings** | Noise or surface irregularities | Enable Kalman filter; increase `max_retry` |
| **Incorrect distance** | Wrong `tankHeight` value | Measure actual distance from sensor to tank bottom |
| **Sensor not responding** | 5V ECHO direct to ESP32 | Use direct connection (3.3V logic is safe) |

### Important Notes

- **Measurement cycle:** Minimum 50 ms between readings
- **Blind area:** Readings below 2 cm are unreliable
- **Surface:** Irregular surfaces may require multiple measurements

---

## 🔗 References

- **Development Discussion:** [DeepSeek Chat Thread](https://chat.deepseek.com/a/chat/s/2ac612d7-8f73-465a-b9ea-002bef39e48b)
- **MySonarJC Library:** [GitHub - ponslet/MySonarJC](https://github.com/ponslet/MySonarJC) – inspiration for Kalman filter implementation
- **RCWL-1670 Datasheet:** [Kinsten.com.tw](https://www.kinsten.com.tw/index.php?route=product/product&product_id=80535)
- **Kalman Filter for Ultrasonic Sensors:** Research on noise reduction in distance measurements

---

## 📄 License

MIT License – feel free to use, modify, and distribute.

---

## 🙏 Acknowledgements

- Based on principles from the MySonarJC library
- Kalman filter implementation adapted for ESP-IDF
- Special thanks to the ESP32 community for testing and feedback
```