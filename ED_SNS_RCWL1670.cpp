// ED_SNS_RCWL1670.cpp
#include "ED_SNS_RCWL1670.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"          // for esp_rom_delay_us
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"        // for vTaskDelay

static const char *TAG = "RCWL1670";

namespace ed_sns {

// -----------------------------------------------------------------------------
// Constructor
// -----------------------------------------------------------------------------
RCWL1670::RCWL1670(gpio_num_t trig_pin, gpio_num_t echo_pin,
                   uint16_t min_dist, uint16_t max_dist,
                   uint8_t max_retry, uint16_t fine_tune,
                   bool debug)
    : trig_pin_(trig_pin), echo_pin_(echo_pin),
      min_dist_(min_dist), max_dist_(max_dist),
      max_retry_(max_retry), fine_tune_(fine_tune),
      debug_(debug),
      kf_q_(0.01f), kf_r_(0.1f),   // Tune these for your environment
      kf_x_(0.0f), kf_p_(1.0f),
      kf_initialised_(false)
{
    // Clamp fine_tune to a sensible range
    if (fine_tune_ < 50)  fine_tune_ = 50;
    if (fine_tune_ > 300) fine_tune_ = 300;
}

// -----------------------------------------------------------------------------
// Destructor – clean up GPIOs
// -----------------------------------------------------------------------------
RCWL1670::~RCWL1670() {
    // Set both pins to input, high-impedance to save power
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << trig_pin_) | (1ULL << echo_pin_),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    ESP_LOGD(TAG, "GPIOs released");
}

// -----------------------------------------------------------------------------
// init()
// -----------------------------------------------------------------------------
esp_err_t RCWL1670::init() {
    // TRIG: output
    gpio_config_t trig_cfg = {
        .pin_bit_mask = (1ULL << trig_pin_),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&trig_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TRIG config failed");
        return ret;
    }

    // ECHO: input
    gpio_config_t echo_cfg = {
        .pin_bit_mask = (1ULL << echo_pin_),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&echo_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ECHO config failed");
        return ret;
    }

    gpio_set_level(trig_pin_, 0);
    reset_filter();
    ESP_LOGI(TAG, "Init OK (trig=%d, echo=%d)", trig_pin_, echo_pin_);
    return ESP_OK;
}

// -----------------------------------------------------------------------------
// send_trigger()
// -----------------------------------------------------------------------------
esp_err_t RCWL1670::send_trigger() {
    gpio_set_level(trig_pin_, 0);
    esp_rom_delay_us(2);
    gpio_set_level(trig_pin_, 1);
    esp_rom_delay_us(10);
    gpio_set_level(trig_pin_, 0);
    return ESP_OK;
}

// -----------------------------------------------------------------------------
// measure_pulse()
// -----------------------------------------------------------------------------
uint32_t RCWL1670::measure_pulse() {
    // Timeout = max_dist * 58 (µs per cm) + fine_tune
    uint32_t timeout_us = (max_dist_ * 58) + fine_tune_;
    uint32_t start = esp_timer_get_time();

    // Wait for ECHO to go HIGH
    while (gpio_get_level(echo_pin_) == 0) {
        if ((esp_timer_get_time() - start) > timeout_us) {
            if (debug_) ESP_LOGW(TAG, "Timeout waiting for ECHO start");
            return 0;
        }
    }

    // Measure HIGH pulse width
    start = esp_timer_get_time();
    while (gpio_get_level(echo_pin_) == 1) {
        if ((esp_timer_get_time() - start) > timeout_us) {
            if (debug_) ESP_LOGW(TAG, "Timeout waiting for ECHO end");
            return 0;
        }
    }
    return (esp_timer_get_time() - start);
}

// -----------------------------------------------------------------------------
// is_valid()
// -----------------------------------------------------------------------------
bool RCWL1670::is_valid(uint16_t dist) const {
    return (dist >= min_dist_ && dist <= max_dist_);
}

// -----------------------------------------------------------------------------
// measure()
// -----------------------------------------------------------------------------
esp_err_t RCWL1670::measure(uint16_t &distance) {
    distance = 0;

    for (uint8_t attempt = 0; attempt <= max_retry_; ++attempt) {
        if (attempt > 0) {
            vTaskDelay(pdMS_TO_TICKS(10));  // small delay between retries
        }

        if (send_trigger() != ESP_OK) continue;

        uint32_t pulse_us = measure_pulse();
        if (pulse_us == 0) continue;

        // distance (cm) = pulse (µs) * 0.034 / 2 = pulse * 0.017
        uint16_t raw = (uint16_t)(pulse_us * 0.017f);

        if (is_valid(raw)) {
            distance = raw;
            if (debug_) {
                ESP_LOGI(TAG, "Echo: %lu µs → %u cm", pulse_us, distance);
            }
            return ESP_OK;
        }
    }

    if (debug_) ESP_LOGW(TAG, "All retries failed");
    return ESP_FAIL;
}

// -----------------------------------------------------------------------------
// apply_kalman()
// -----------------------------------------------------------------------------
void RCWL1670::apply_kalman(float raw, float &out) {
    if (!kf_initialised_) {
        kf_x_ = raw;
        kf_p_ = 1.0f;
        kf_initialised_ = true;
        out = raw;
        return;
    }

    // Prediction
    kf_p_ = kf_p_ + kf_q_;

    // Update
    float k = kf_p_ / (kf_p_ + kf_r_);
    kf_x_ = kf_x_ + k * (raw - kf_x_);
    kf_p_ = (1.0f - k) * kf_p_;

    out = kf_x_;
}

// -----------------------------------------------------------------------------
// measure_filtered()
// -----------------------------------------------------------------------------
esp_err_t RCWL1670::measure_filtered(float &filtered) {
    uint16_t raw;
    esp_err_t ret = measure(raw);
    if (ret != ESP_OK) {
        filtered = 0.0f;
        return ret;
    }
    apply_kalman((float)raw, filtered);
    return ESP_OK;
}

// -----------------------------------------------------------------------------
// reset_filter()
// -----------------------------------------------------------------------------
void RCWL1670::reset_filter() {
    kf_x_ = 0.0f;
    kf_p_ = 1.0f;
    kf_initialised_ = false;
}

// -----------------------------------------------------------------------------
// set_debug()
// -----------------------------------------------------------------------------
void RCWL1670::set_debug(bool enable) {
    debug_ = enable;
}

// -----------------------------------------------------------------------------
// get_config()
// -----------------------------------------------------------------------------
RCWL1670::Config RCWL1670::get_config() const {
    return { trig_pin_, echo_pin_, min_dist_, max_dist_,
             max_retry_, fine_tune_, debug_ };
}

} // namespace ed_sns