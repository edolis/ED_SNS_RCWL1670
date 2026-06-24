// ED_SNS_RCWL1670.hpp
#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "esp_err.h"

namespace ed_sns {

/**
 * @brief RCWL-1670 ultrasonic distance sensor driver for ESP-IDF.
 *
 * Flat-file component. Manages 1 sensor with retries, fine-tuning,
 * debug logging, and a built-in Kalman filter for stable water-level readings.
 */
class RCWL1670 {
public:
    /**
     * @brief Construct a new RCWL1670 object.
     *
     * @param trig_pin   GPIO for TRIG (TX) – output from ESP32
     * @param echo_pin   GPIO for ECHO (RX) – input to ESP32 (must be 3.3V safe!)
     * @param min_dist   Minimum measurable distance in cm (default 5)
     * @param max_dist   Maximum measurable distance in cm (default 400)
     * @param max_retry  Number of retries on failed reading (default 2)
     * @param fine_tune  Echo timeout adjustment (50‑300, default 200)
     * @param debug      Enable serial debug output (default false)
     */
    RCWL1670(gpio_num_t trig_pin, gpio_num_t echo_pin,
             uint16_t min_dist = 5, uint16_t max_dist = 400,
             uint8_t max_retry = 2, uint16_t fine_tune = 200,
             bool debug = false);

    /**
     * @brief Destroy the object – releases GPIOs and cleans up.
     */
    ~RCWL1670();

    /**
     * @brief Initialise the GPIO pins.
     * @return ESP_OK on success, else error code.
     */
    esp_err_t init();

    /**
     * @brief Take a single raw measurement.
     * @param distance [out] Distance in cm (0 on error).
     * @return ESP_OK if valid, ESP_FAIL otherwise.
     */
    esp_err_t measure(uint16_t &distance);

    /**
     * @brief Take a measurement and apply the Kalman filter.
     * @param filtered [out] Filtered distance in cm.
     * @return ESP_OK if valid, ESP_FAIL otherwise.
     */
    esp_err_t measure_filtered(float &filtered);

    /**
     * @brief Reset the internal Kalman filter state.
     */
    void reset_filter();

    /**
     * @brief Enable/disable debug logging.
     */
    void set_debug(bool enable);

    /**
     * @brief Get current configuration.
     */
    struct Config {
        gpio_num_t trig_pin;
        gpio_num_t echo_pin;
        uint16_t   min_dist;
        uint16_t   max_dist;
        uint8_t    max_retry;
        uint16_t   fine_tune;
        bool       debug;
    };
    Config get_config() const;

private:
    // Hardware config
    gpio_num_t trig_pin_;
    gpio_num_t echo_pin_;
    uint16_t   min_dist_;
    uint16_t   max_dist_;
    uint8_t    max_retry_;
    uint16_t   fine_tune_;
    bool       debug_;

    // Kalman filter variables
    float      kf_q_;       // process noise
    float      kf_r_;       // measurement noise
    float      kf_x_;       // estimated value
    float      kf_p_;       // estimation error
    bool       kf_initialised_;

    // Internal helpers
    esp_err_t send_trigger();
    uint32_t  measure_pulse();
    bool      is_valid(uint16_t dist) const;
    void      apply_kalman(float raw, float &out);
};

} // namespace ed_sns