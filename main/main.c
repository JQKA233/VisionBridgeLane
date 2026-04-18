#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "VL53L1X"

#define VL53L1X_I2C_PORT               I2C_NUM_0
#define VL53L1X_I2C_SDA_GPIO           GPIO_NUM_1
#define VL53L1X_I2C_SCL_GPIO           GPIO_NUM_2
#define VL53L1X_I2C_SPEED_HZ           400000
#define VL53L1X_I2C_TIMEOUT_MS         500
#define VL53L1X_I2C_ADDR_7BIT          0x29
#define MOTOR_IN1_GPIO                 GPIO_NUM_4
#define MOTOR_IN2_GPIO                 GPIO_NUM_5
#define MOTOR_IN3_GPIO                 GPIO_NUM_6
#define MOTOR_IN4_GPIO                 GPIO_NUM_7
#define MOTOR_TEST_RUN_MS              350
#define MOTOR_TEST_PAUSE_MS            250

#define VL53L1X_DISTANCE_MODE_SHORT    1
#define VL53L1X_DISTANCE_MODE_LONG     2
#define VL53L1X_TIMING_BUDGET_MS       50
#define VL53L1X_INTERMEASUREMENT_MS    55

#define VL53L1X_REG_GPIO_HV_MUX_CTRL                       0x0030
#define VL53L1X_REG_GPIO_TIO_HV_STATUS                     0x0031
#define VL53L1X_REG_PHASECAL_TIMEOUT_MACROP               0x004B
#define VL53L1X_REG_VHV_TIMEOUT_MACROP_LOOP_BOUND         0x0008
#define VL53L1X_REG_INTERRUPT_CONFIG_GPIO                 0x0046
#define VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI      0x005E
#define VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI      0x0061
#define VL53L1X_REG_SYSTEM_INTERMEASUREMENT_PERIOD        0x006C
#define VL53L1X_REG_SYSTEM_INTERRUPT_CLEAR                0x0086
#define VL53L1X_REG_SYSTEM_MODE_START                     0x0087
#define VL53L1X_REG_RESULT_RANGE_STATUS                   0x0089
#define VL53L1X_REG_RESULT_SPAD_NB                        0x008C
#define VL53L1X_REG_RESULT_AMBIENT_RATE                   0x0090
#define VL53L1X_REG_RESULT_DISTANCE_MM                    0x0096
#define VL53L1X_REG_RESULT_SIGNAL_RATE                    0x0098
#define VL53L1X_REG_ROI_CONFIG_USER_ROI_CENTRE_SPAD       0x007F
#define VL53L1X_REG_ROI_CONFIG_USER_ROI_XY_SIZE           0x0080
#define VL53L1X_REG_RESULT_OSC_CALIBRATE_VAL              0x00DE
#define VL53L1X_REG_FIRMWARE_SYSTEM_STATUS                0x00E5
#define VL53L1X_REG_IDENTIFICATION_MODEL_ID               0x010F

#define VL53L1X_ZONE_ROWS                                 1
#define VL53L1X_ZONE_COLS                                 1
#define VL53L1X_ZONE_COUNT                                (VL53L1X_ZONE_ROWS * VL53L1X_ZONE_COLS)
#define VL53L1X_ROI_WIDTH                                 16
#define VL53L1X_ROI_HEIGHT                                16

static const uint8_t vl53l1x_zone_centers[VL53L1X_ZONE_COUNT] = {
    199,
};

static const uint8_t vl53l1x_default_configuration[] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08,
    0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8,
    0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01,
    0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00
};

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
} vl53l1x_context_t;

static void motor_set_outputs(int in1, int in2, int in3, int in4)
{
    gpio_set_level(MOTOR_IN1_GPIO, in1);
    gpio_set_level(MOTOR_IN2_GPIO, in2);
    gpio_set_level(MOTOR_IN3_GPIO, in3);
    gpio_set_level(MOTOR_IN4_GPIO, in4);
}

static void motor_stop(void)
{
    motor_set_outputs(0, 0, 0, 0);
}

static void motor_init(void)
{
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << MOTOR_IN1_GPIO) |
                        (1ULL << MOTOR_IN2_GPIO) |
                        (1ULL << MOTOR_IN3_GPIO) |
                        (1ULL << MOTOR_IN4_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&io_conf));
    motor_stop();
}

static void motor_turn_left(void)
{
    motor_set_outputs(0, 1, 1, 0);
}

static void motor_turn_right(void)
{
    motor_set_outputs(1, 0, 0, 1);
}

static void motor_self_test(void)
{
    ESP_LOGI(TAG, "Motor self-test start: left x2, right x2");
    motor_stop();
    vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PAUSE_MS));

    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "Motor self-test: left turn %d/2", i + 1);
        motor_turn_left();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_RUN_MS));
        motor_stop();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PAUSE_MS));
    }

    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "Motor self-test: right turn %d/2", i + 1);
        motor_turn_right();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_RUN_MS));
        motor_stop();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_TEST_PAUSE_MS));
    }

    ESP_LOGI(TAG, "Motor self-test done");
}

static esp_err_t vl53l1x_write_bytes(i2c_master_dev_handle_t dev, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t buffer[2 + 4];

    if (len > 4) {
        return ESP_ERR_INVALID_ARG;
    }

    buffer[0] = (uint8_t)(reg >> 8);
    buffer[1] = (uint8_t)(reg & 0xFF);
    for (size_t i = 0; i < len; i++) {
        buffer[2 + i] = data[i];
    }

    return i2c_master_transmit(dev, buffer, len + 2, VL53L1X_I2C_TIMEOUT_MS);
}

static esp_err_t vl53l1x_read_bytes(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t reg_buf[2] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF),
    };

    return i2c_master_transmit_receive(dev, reg_buf, sizeof(reg_buf), data, len, VL53L1X_I2C_TIMEOUT_MS);
}

static esp_err_t vl53l1x_write_byte(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t value)
{
    return vl53l1x_write_bytes(dev, reg, &value, 1);
}

static esp_err_t vl53l1x_read_byte(i2c_master_dev_handle_t dev, uint16_t reg, uint8_t *value)
{
    return vl53l1x_read_bytes(dev, reg, value, 1);
}

static esp_err_t vl53l1x_write_word(i2c_master_dev_handle_t dev, uint16_t reg, uint16_t value)
{
    uint8_t data[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF),
    };

    return vl53l1x_write_bytes(dev, reg, data, sizeof(data));
}

static esp_err_t vl53l1x_read_word(i2c_master_dev_handle_t dev, uint16_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t ret = vl53l1x_read_bytes(dev, reg, data, sizeof(data));
    if (ret != ESP_OK) {
        return ret;
    }

    *value = ((uint16_t)data[0] << 8) | data[1];
    return ESP_OK;
}

static esp_err_t vl53l1x_write_dword(i2c_master_dev_handle_t dev, uint16_t reg, uint32_t value)
{
    uint8_t data[4] = {
        (uint8_t)(value >> 24),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF),
    };

    return vl53l1x_write_bytes(dev, reg, data, sizeof(data));
}

static esp_err_t vl53l1x_read_model_id(i2c_master_dev_handle_t dev, uint16_t *model_id)
{
    return vl53l1x_read_word(dev, VL53L1X_REG_IDENTIFICATION_MODEL_ID, model_id);
}

static esp_err_t vl53l1x_wait_for_boot(i2c_master_dev_handle_t dev)
{
    const TickType_t delay_ticks = pdMS_TO_TICKS(2);
    const int max_attempts = 50;

    for (int attempt = 0; attempt < max_attempts; attempt++) {
        uint8_t state = 0;
        esp_err_t ret = vl53l1x_read_byte(dev, VL53L1X_REG_FIRMWARE_SYSTEM_STATUS, &state);
        if (ret == ESP_OK && state != 0) {
            return ESP_OK;
        }
        vTaskDelay(delay_ticks);
    }

    return ESP_ERR_TIMEOUT;
}

static esp_err_t vl53l1x_sensor_init(i2c_master_dev_handle_t dev)
{
    for (uint16_t reg = 0x002D; reg <= 0x0087; reg++) {
        esp_err_t ret = vl53l1x_write_byte(dev, reg, vl53l1x_default_configuration[reg - 0x002D]);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_SYSTEM_MODE_START, 0x40), TAG, "start init ranging failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01), TAG, "clear init interrupt failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_SYSTEM_MODE_START, 0x00), TAG, "stop init ranging failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_VHV_TIMEOUT_MACROP_LOOP_BOUND, 0x09), TAG, "set VHV loop bound failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x000B, 0x00), TAG, "set VHV start point failed");

    return ESP_OK;
}

static esp_err_t vl53l1x_get_distance_mode(i2c_master_dev_handle_t dev, uint16_t *distance_mode)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_REG_PHASECAL_TIMEOUT_MACROP, &value), TAG, "read distance mode failed");

    if (value == 0x14) {
        *distance_mode = VL53L1X_DISTANCE_MODE_SHORT;
    } else if (value == 0x0A) {
        *distance_mode = VL53L1X_DISTANCE_MODE_LONG;
    } else {
        *distance_mode = 0;
    }

    return ESP_OK;
}

static esp_err_t vl53l1x_set_distance_mode(i2c_master_dev_handle_t dev, uint16_t distance_mode)
{
    if (distance_mode == VL53L1X_DISTANCE_MODE_SHORT) {
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_PHASECAL_TIMEOUT_MACROP, 0x14), TAG, "set short phasecal failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0060, 0x07), TAG, "set short VCSEL A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0063, 0x05), TAG, "set short VCSEL B failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0069, 0x38), TAG, "set short valid phase high failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0078, 0x07), TAG, "set short WOI failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x007A, 0x06), TAG, "set short initial phase failed");
    } else if (distance_mode == VL53L1X_DISTANCE_MODE_LONG) {
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_REG_PHASECAL_TIMEOUT_MACROP, 0x0A), TAG, "set long phasecal failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0060, 0x0F), TAG, "set long VCSEL A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0063, 0x0D), TAG, "set long VCSEL B failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0069, 0xB8), TAG, "set long valid phase high failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x0078, 0x0F), TAG, "set long WOI failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, 0x007A, 0x0E), TAG, "set long initial phase failed");
    } else {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

static esp_err_t vl53l1x_set_timing_budget_ms(i2c_master_dev_handle_t dev, uint16_t timing_budget_ms)
{
    uint16_t distance_mode = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_get_distance_mode(dev, &distance_mode), TAG, "get distance mode failed");

    if (distance_mode == VL53L1X_DISTANCE_MODE_SHORT) {
        switch (timing_budget_ms) {
        case 15:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x001D), TAG, "set TB 15 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x0027), TAG, "set TB 15 B failed");
            return ESP_OK;
        case 20:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x0051), TAG, "set TB 20 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x006E), TAG, "set TB 20 B failed");
            return ESP_OK;
        case 33:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x00D6), TAG, "set TB 33 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x006E), TAG, "set TB 33 B failed");
            return ESP_OK;
        case 50:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x01AE), TAG, "set TB 50 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x01E8), TAG, "set TB 50 B failed");
            return ESP_OK;
        case 100:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x02E1), TAG, "set TB 100 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x0388), TAG, "set TB 100 B failed");
            return ESP_OK;
        case 200:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x03E1), TAG, "set TB 200 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x0496), TAG, "set TB 200 B failed");
            return ESP_OK;
        case 500:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x0591), TAG, "set TB 500 A failed");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x05C1), TAG, "set TB 500 B failed");
            return ESP_OK;
        default:
            return ESP_ERR_INVALID_ARG;
        }
    }

    switch (timing_budget_ms) {
    case 20:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x001E), TAG, "set TB 20 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x0022), TAG, "set TB 20 B failed");
        return ESP_OK;
    case 33:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x0060), TAG, "set TB 33 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x006E), TAG, "set TB 33 B failed");
        return ESP_OK;
    case 50:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x00AD), TAG, "set TB 50 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x00C6), TAG, "set TB 50 B failed");
        return ESP_OK;
    case 100:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x01CC), TAG, "set TB 100 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x01EA), TAG, "set TB 100 B failed");
        return ESP_OK;
    case 200:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x02D9), TAG, "set TB 200 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x02F8), TAG, "set TB 200 B failed");
        return ESP_OK;
    case 500:
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_A_HI, 0x048F), TAG, "set TB 500 A failed");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_REG_RANGE_CONFIG_TIMEOUT_MACROP_B_HI, 0x04A4), TAG, "set TB 500 B failed");
        return ESP_OK;
    default:
        return ESP_ERR_INVALID_ARG;
    }
}

static esp_err_t vl53l1x_set_intermeasurement_ms(i2c_master_dev_handle_t dev, uint16_t intermeasurement_ms)
{
    uint16_t pll = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_REG_RESULT_OSC_CALIBRATE_VAL, &pll), TAG, "read osc calibrate failed");
    pll &= 0x03FF;

    return vl53l1x_write_dword(
        dev,
        VL53L1X_REG_SYSTEM_INTERMEASUREMENT_PERIOD,
        (uint32_t)(pll * intermeasurement_ms * 1.075f)
    );
}

static esp_err_t vl53l1x_set_roi(i2c_master_dev_handle_t dev, uint8_t width, uint8_t height)
{
    if (width < 4 || width > 16 || height < 4 || height > 16) {
        return ESP_ERR_INVALID_ARG;
    }

    return vl53l1x_write_byte(
        dev,
        VL53L1X_REG_ROI_CONFIG_USER_ROI_XY_SIZE,
        (uint8_t)(((height - 1U) << 4) | (width - 1U))
    );
}

static esp_err_t vl53l1x_set_roi_center(i2c_master_dev_handle_t dev, uint8_t center_spad)
{
    return vl53l1x_write_byte(dev, VL53L1X_REG_ROI_CONFIG_USER_ROI_CENTRE_SPAD, center_spad);
}

static esp_err_t vl53l1x_get_interrupt_polarity(i2c_master_dev_handle_t dev, uint8_t *polarity)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_REG_GPIO_HV_MUX_CTRL, &value), TAG, "read interrupt polarity failed");
    *polarity = !((value & 0x10U) >> 4);
    return ESP_OK;
}

static esp_err_t vl53l1x_check_for_data_ready(i2c_master_dev_handle_t dev, bool *is_ready)
{
    uint8_t polarity = 0;
    uint8_t gpio_status = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_get_interrupt_polarity(dev, &polarity), TAG, "get interrupt polarity failed");
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_REG_GPIO_TIO_HV_STATUS, &gpio_status), TAG, "read gpio status failed");

    *is_ready = ((gpio_status & 0x01U) == polarity);
    return ESP_OK;
}

static esp_err_t vl53l1x_clear_interrupt(i2c_master_dev_handle_t dev)
{
    return vl53l1x_write_byte(dev, VL53L1X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
}

static esp_err_t vl53l1x_start_ranging(i2c_master_dev_handle_t dev)
{
    return vl53l1x_write_byte(dev, VL53L1X_REG_SYSTEM_MODE_START, 0x40);
}

static esp_err_t vl53l1x_get_distance_mm(i2c_master_dev_handle_t dev, uint16_t *distance_mm)
{
    return vl53l1x_read_word(dev, VL53L1X_REG_RESULT_DISTANCE_MM, distance_mm);
}

static esp_err_t vl53l1x_get_signal_rate_kcps(i2c_master_dev_handle_t dev, uint16_t *signal_rate_kcps)
{
    uint16_t value = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_REG_RESULT_SIGNAL_RATE, &value), TAG, "read signal rate failed");
    *signal_rate_kcps = (uint16_t)(value * 8U);
    return ESP_OK;
}

static esp_err_t vl53l1x_get_ambient_rate_kcps(i2c_master_dev_handle_t dev, uint16_t *ambient_rate_kcps)
{
    uint16_t value = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_REG_RESULT_AMBIENT_RATE, &value), TAG, "read ambient rate failed");
    *ambient_rate_kcps = (uint16_t)(value * 8U);
    return ESP_OK;
}

static esp_err_t vl53l1x_get_range_status(i2c_master_dev_handle_t dev, uint8_t *range_status)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_REG_RESULT_RANGE_STATUS, &value), TAG, "read range status failed");

    value &= 0x1FU;
    switch (value) {
    case 9:  value = 0; break;
    case 6:  value = 1; break;
    case 4:  value = 2; break;
    case 8:  value = 3; break;
    case 5:  value = 4; break;
    case 3:  value = 5; break;
    case 19: value = 6; break;
    case 7:  value = 7; break;
    case 12: value = 9; break;
    case 18: value = 10; break;
    case 22: value = 11; break;
    case 23: value = 12; break;
    case 13: value = 13; break;
    default: value = 255; break;
    }

    *range_status = value;
    return ESP_OK;
}

static esp_err_t vl53l1x_i2c_init(vl53l1x_context_t *ctx)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = VL53L1X_I2C_PORT,
        .sda_io_num = VL53L1X_I2C_SDA_GPIO,
        .scl_io_num = VL53L1X_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    const i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L1X_I2C_ADDR_7BIT,
        .scl_speed_hz = VL53L1X_I2C_SPEED_HZ,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &ctx->bus), TAG, "create I2C bus failed");
    ESP_RETURN_ON_ERROR(i2c_master_probe(ctx->bus, VL53L1X_I2C_ADDR_7BIT, VL53L1X_I2C_TIMEOUT_MS), TAG, "VL53L1X probe failed");
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(ctx->bus, &dev_config, &ctx->dev), TAG, "add VL53L1X device failed");

    return ESP_OK;
}

static void vl53l1x_scan_i2c_bus(i2c_master_bus_handle_t bus)
{
    bool found_device = false;

    ESP_LOGI(TAG, "Scanning I2C bus...");
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        esp_err_t ret = i2c_master_probe(bus, addr, 50);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Found I2C device at 0x%02X", addr);
            found_device = true;
        }
    }

    if (!found_device) {
        ESP_LOGW(TAG, "No I2C device responded on GPIO%d/GPIO%d", VL53L1X_I2C_SDA_GPIO, VL53L1X_I2C_SCL_GPIO);
    }
}

static void vl53l1x_print_frame(const int32_t *zones_mm, float frame_hz)
{
    char line[192];
    int len = snprintf(line, sizeof(line), "Z");

    for (size_t i = 0; i < VL53L1X_ZONE_COUNT && len > 0 && len < (int)sizeof(line); i++) {
        len += snprintf(line + len, sizeof(line) - (size_t)len, ",%ld", (long)zones_mm[i]);
    }

    if (len > 0 && len < (int)sizeof(line)) {
        (void)snprintf(line + len, sizeof(line) - (size_t)len, ",HZ,%.2f\n", frame_hz);
        printf("%s", line);
    }
}

void app_main(void)
{
    vl53l1x_context_t ctx = {0};
    uint16_t model_id = 0;
    int32_t zone_distance_mm[VL53L1X_ZONE_COUNT] = {0};
    int64_t last_frame_us = 0;
    size_t zone_index = 0;

    motor_init();
    motor_self_test();

    ESP_LOGI(TAG, "Init I2C on SDA=GPIO%d, SCL=GPIO%d", VL53L1X_I2C_SDA_GPIO, VL53L1X_I2C_SCL_GPIO);
    while (true) {
        esp_err_t ret = vl53l1x_i2c_init(&ctx);
        if (ret == ESP_OK) {
            break;
        }

        ESP_LOGE(TAG, "VL53L1X init failed: %s", esp_err_to_name(ret));
        if (ctx.bus != NULL) {
            vl53l1x_scan_i2c_bus(ctx.bus);
            i2c_del_master_bus(ctx.bus);
            ctx.bus = NULL;
            ctx.dev = NULL;
        }
        ESP_LOGW(TAG, "Check wiring: SDA->GPIO1, SCL->GPIO2, XSHUT must be high, and SDA/SCL need pull-ups. Retry in 2s.");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    vTaskDelay(pdMS_TO_TICKS(5));

    ESP_ERROR_CHECK(vl53l1x_wait_for_boot(ctx.dev));
    ESP_ERROR_CHECK(vl53l1x_read_model_id(ctx.dev, &model_id));
    ESP_LOGI(TAG, "VL53L1X model id: 0x%04X", model_id);

    ESP_ERROR_CHECK(vl53l1x_sensor_init(ctx.dev));
    ESP_ERROR_CHECK(vl53l1x_set_distance_mode(ctx.dev, VL53L1X_DISTANCE_MODE_LONG));
    ESP_ERROR_CHECK(vl53l1x_set_timing_budget_ms(ctx.dev, VL53L1X_TIMING_BUDGET_MS));
    ESP_ERROR_CHECK(vl53l1x_set_intermeasurement_ms(ctx.dev, VL53L1X_INTERMEASUREMENT_MS));
    ESP_ERROR_CHECK(vl53l1x_set_roi(ctx.dev, VL53L1X_ROI_WIDTH, VL53L1X_ROI_HEIGHT));
    ESP_ERROR_CHECK(vl53l1x_set_roi_center(ctx.dev, vl53l1x_zone_centers[zone_index]));
    ESP_ERROR_CHECK(vl53l1x_start_ranging(ctx.dev));
    ESP_ERROR_CHECK(vl53l1x_clear_interrupt(ctx.dev));

    ESP_LOGI(TAG, "Start 2x2 multizone: mode=LONG, timing_budget=%dms, intermeasurement=%dms, roi=%ux%u",
             VL53L1X_TIMING_BUDGET_MS, VL53L1X_INTERMEASUREMENT_MS, VL53L1X_ROI_WIDTH, VL53L1X_ROI_HEIGHT);

    while (true) {
        bool data_ready = false;
        esp_err_t ret = vl53l1x_check_for_data_ready(ctx.dev, &data_ready);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Data ready check failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!data_ready) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        uint16_t distance_mm = 0;
        uint8_t range_status = 0;

        ret = vl53l1x_get_distance_mm(ctx.dev, &distance_mm);
        if (ret == ESP_OK) {
            ret = vl53l1x_get_range_status(ctx.dev, &range_status);
        }

        if (ret == ESP_OK) {
            zone_distance_mm[zone_index] = (range_status == 0U) ? (int32_t)distance_mm : -((int32_t)range_status + 1);

            size_t next_zone_index = (zone_index + 1U) % VL53L1X_ZONE_COUNT;
            ret = vl53l1x_set_roi_center(ctx.dev, vl53l1x_zone_centers[next_zone_index]);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Set ROI center failed: %s", esp_err_to_name(ret));
            } else if (next_zone_index == 0U) {
                int64_t now_us = esp_timer_get_time();
                float frame_hz = 0.0f;
                if (last_frame_us != 0) {
                    int64_t delta_us = now_us - last_frame_us;
                    if (delta_us > 0) {
                        frame_hz = 1000000.0f / (float)delta_us;
                    }
                }
                last_frame_us = now_us;
                vl53l1x_print_frame(zone_distance_mm, frame_hz);
            }

            if (ret == ESP_OK) {
                zone_index = next_zone_index;
            }
        } else {
            ESP_LOGE(TAG, "Read measurement failed: %s", esp_err_to_name(ret));
        }

        if (ret == ESP_OK) {
            ret = vl53l1x_clear_interrupt(ctx.dev);
        }
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Measurement loop failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}
