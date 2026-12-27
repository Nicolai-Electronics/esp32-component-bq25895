// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

#include "bq25895.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "bq25895_regs.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static char const TAG[] = "BQ25895";

// Interval at which bq25895_adc_wait() checks the CONV_START bit
#define BQ25895_ADC_POLL_MS 10

// Numeric register fields: value = offset + code * step, valid for min <= value <= max
typedef struct {
    uint8_t  reg;
    uint8_t  mask;
    uint8_t  shift;
    uint16_t offset;
    uint16_t step;
    uint16_t min;
    uint16_t max;
} bq25895_field_t;

static bq25895_field_t const field_iinlim = {
    .reg    = BQ25895_REG_00,
    .mask   = BQ25895_REG00_IINLIM_MASK,
    .shift  = 0,
    .offset = 100,
    .step   = 50,
    .min    = BQ25895_INPUT_CURRENT_LIMIT_MIN_MA,
    .max    = BQ25895_INPUT_CURRENT_LIMIT_MAX_MA,
};

static bq25895_field_t const field_vindpm_os = {
    .reg    = BQ25895_REG_01,
    .mask   = BQ25895_REG01_VINDPM_OS_MASK,
    .shift  = 0,
    .offset = 0,
    .step   = 100,
    .min    = 0,
    .max    = BQ25895_VINDPM_OFFSET_MAX_MV,
};

static bq25895_field_t const field_sys_min = {
    .reg    = BQ25895_REG_03,
    .mask   = BQ25895_REG03_SYS_MIN_MASK,
    .shift  = BQ25895_REG03_SYS_MIN_SHIFT,
    .offset = 3000,
    .step   = 100,
    .min    = BQ25895_MIN_SYSTEM_VOLTAGE_MIN_MV,
    .max    = BQ25895_MIN_SYSTEM_VOLTAGE_MAX_MV,
};

static bq25895_field_t const field_ichg = {
    .reg    = BQ25895_REG_04,
    .mask   = BQ25895_REG04_ICHG_MASK,
    .shift  = 0,
    .offset = 0,
    .step   = 64,
    .min    = 0,
    .max    = BQ25895_CHARGE_CURRENT_MAX_MA,
};

static bq25895_field_t const field_iprechg = {
    .reg    = BQ25895_REG_05,
    .mask   = BQ25895_REG05_IPRECHG_MASK,
    .shift  = BQ25895_REG05_IPRECHG_SHIFT,
    .offset = 64,
    .step   = 64,
    .min    = BQ25895_PRECHARGE_CURRENT_MIN_MA,
    .max    = BQ25895_PRECHARGE_CURRENT_MAX_MA,
};

static bq25895_field_t const field_iterm = {
    .reg    = BQ25895_REG_05,
    .mask   = BQ25895_REG05_ITERM_MASK,
    .shift  = 0,
    .offset = 64,
    .step   = 64,
    .min    = BQ25895_TERMINATION_CURRENT_MIN_MA,
    .max    = BQ25895_TERMINATION_CURRENT_MAX_MA,
};

static bq25895_field_t const field_vreg = {
    .reg    = BQ25895_REG_06,
    .mask   = BQ25895_REG06_VREG_MASK,
    .shift  = BQ25895_REG06_VREG_SHIFT,
    .offset = 3840,
    .step   = 16,
    .min    = BQ25895_CHARGE_VOLTAGE_MIN_MV,
    .max    = BQ25895_CHARGE_VOLTAGE_MAX_MV,
};

static bq25895_field_t const field_bat_comp = {
    .reg    = BQ25895_REG_08,
    .mask   = BQ25895_REG08_BAT_COMP_MASK,
    .shift  = BQ25895_REG08_BAT_COMP_SHIFT,
    .offset = 0,
    .step   = 20,
    .min    = 0,
    .max    = BQ25895_IR_COMPENSATION_MAX_MOHM,
};

static bq25895_field_t const field_vclamp = {
    .reg    = BQ25895_REG_08,
    .mask   = BQ25895_REG08_VCLAMP_MASK,
    .shift  = BQ25895_REG08_VCLAMP_SHIFT,
    .offset = 0,
    .step   = 32,
    .min    = 0,
    .max    = BQ25895_IR_COMPENSATION_CLAMP_MAX_MV,
};

static bq25895_field_t const field_boostv = {
    .reg    = BQ25895_REG_0A,
    .mask   = BQ25895_REG0A_BOOSTV_MASK,
    .shift  = BQ25895_REG0A_BOOSTV_SHIFT,
    .offset = 4550,
    .step   = 64,
    .min    = BQ25895_BOOST_VOLTAGE_MIN_MV,
    .max    = BQ25895_BOOST_VOLTAGE_MAX_MV,
};

static bq25895_field_t const field_vindpm = {
    .reg    = BQ25895_REG_0D,
    .mask   = BQ25895_REG0D_VINDPM_MASK,
    .shift  = 0,
    .offset = 2600,
    .step   = 100,
    .min    = BQ25895_VINDPM_MIN_MV,
    .max    = BQ25895_VINDPM_MAX_MV,
};

#define CHECK_HANDLE(handle) \
    ESP_RETURN_ON_FALSE((handle) && (handle)->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized")
#define CHECK_ARG(arg) ESP_RETURN_ON_FALSE((arg), ESP_ERR_INVALID_ARG, TAG, "Argument " #arg " is NULL")

// Low level register access, the caller holds the mutex

static esp_err_t bq25895_read_reg(bq25895_handle_t* handle, uint8_t reg, uint8_t* value) {
    return i2c_master_transmit_receive(handle->dev_handle, &reg, 1, value, 1, handle->timeout_ms);
}

static esp_err_t bq25895_read_regs(bq25895_handle_t* handle, uint8_t reg, uint8_t* values, size_t count) {
    return i2c_master_transmit_receive(handle->dev_handle, &reg, 1, values, count, handle->timeout_ms);
}

static esp_err_t bq25895_write_reg(bq25895_handle_t* handle, uint8_t reg, uint8_t value) {
    uint8_t buffer[2] = {reg, value};
    return i2c_master_transmit(handle->dev_handle, buffer, sizeof(buffer), handle->timeout_ms);
}

static esp_err_t bq25895_update_reg(bq25895_handle_t* handle, uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t   current = 0;
    esp_err_t res     = bq25895_read_reg(handle, reg, &current);
    if (res != ESP_OK) {
        return res;
    }
    return bq25895_write_reg(handle, reg, (current & ~mask) | (value & mask));
}

// Locked helpers

static esp_err_t bq25895_locked_read(bq25895_handle_t* handle, uint8_t reg, uint8_t* value) {
    CHECK_HANDLE(handle);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_read_reg(handle, reg, value);
    xSemaphoreGive(handle->mutex);
    return res;
}

static esp_err_t bq25895_locked_update(bq25895_handle_t* handle, uint8_t reg, uint8_t mask, uint8_t value) {
    CHECK_HANDLE(handle);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_update_reg(handle, reg, mask, value);
    xSemaphoreGive(handle->mutex);
    return res;
}

static esp_err_t bq25895_set_bit(bq25895_handle_t* handle, uint8_t reg, uint8_t bit, bool enable) {
    return bq25895_locked_update(handle, reg, bit, enable ? bit : 0);
}

static esp_err_t bq25895_get_bit(bq25895_handle_t* handle, uint8_t reg, uint8_t bit, bool* out_enabled) {
    CHECK_ARG(out_enabled);
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, reg, &value), TAG, "Failed to read register 0x%02X", reg);
    *out_enabled = (value & bit) != 0;
    return ESP_OK;
}

static esp_err_t bq25895_field_encode(bq25895_field_t const* field, uint32_t value, uint8_t* out_bits) {
    if (value < field->min || value > field->max) {
        ESP_LOGE(TAG, "Value %" PRIu32 " out of range (%u to %u)", value, field->min, field->max);
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t code = (value - field->offset) / field->step;  // Rounds down
    *out_bits     = (uint8_t)((code << field->shift) & field->mask);
    return ESP_OK;
}

static uint16_t bq25895_field_decode(bq25895_field_t const* field, uint8_t reg_value) {
    uint8_t code = (reg_value & field->mask) >> field->shift;
    return field->offset + code * field->step;
}

static esp_err_t bq25895_set_field(bq25895_handle_t* handle, bq25895_field_t const* field, uint32_t value) {
    uint8_t bits = 0;
    ESP_RETURN_ON_ERROR(bq25895_field_encode(field, value, &bits), TAG, "Invalid value");
    return bq25895_locked_update(handle, field->reg, field->mask, bits);
}

static esp_err_t bq25895_get_field(bq25895_handle_t* handle, bq25895_field_t const* field, uint16_t* out_value) {
    CHECK_ARG(out_value);
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, field->reg, &value), TAG, "Failed to read register 0x%02X",
                        field->reg);
    *out_value = bq25895_field_decode(field, value);
    return ESP_OK;
}

// Decoding

static void bq25895_decode_status(uint8_t reg0b, bq25895_status_t* status) {
    status->vbus_status =
        (bq25895_vbus_status_t)((reg0b & BQ25895_REG0B_VBUS_STAT_MASK) >> BQ25895_REG0B_VBUS_STAT_SHIFT);
    status->charge_status =
        (bq25895_charge_status_t)((reg0b & BQ25895_REG0B_CHRG_STAT_MASK) >> BQ25895_REG0B_CHRG_STAT_SHIFT);
    status->power_good      = (reg0b & BQ25895_REG0B_PG_STAT) != 0;
    status->usb500          = (reg0b & BQ25895_REG0B_SDP_STAT) != 0;
    status->vsys_regulation = (reg0b & BQ25895_REG0B_VSYS_STAT) != 0;
}

static void bq25895_decode_faults(uint8_t reg0c, bq25895_faults_t* faults) {
    faults->watchdog = (reg0c & BQ25895_REG0C_WATCHDOG_FAULT) != 0;
    faults->boost    = (reg0c & BQ25895_REG0C_BOOST_FAULT) != 0;
    faults->charge =
        (bq25895_charge_fault_t)((reg0c & BQ25895_REG0C_CHRG_FAULT_MASK) >> BQ25895_REG0C_CHRG_FAULT_SHIFT);
    faults->battery_ovp = (reg0c & BQ25895_REG0C_BAT_FAULT) != 0;
    faults->ntc         = (bq25895_ntc_fault_t)(reg0c & BQ25895_REG0C_NTC_FAULT_MASK);
}

// Reads the status and both fault register values, the caller holds the mutex
static esp_err_t bq25895_read_event(bq25895_handle_t* handle, bq25895_event_t* event) {
    uint8_t   reg0b = 0, reg0c_latched = 0, reg0c = 0;
    esp_err_t res = bq25895_read_reg(handle, BQ25895_REG_0B, &reg0b);
    if (res == ESP_OK) res = bq25895_read_reg(handle, BQ25895_REG_0C, &reg0c_latched);
    if (res == ESP_OK) res = bq25895_read_reg(handle, BQ25895_REG_0C, &reg0c);
    if (res == ESP_OK) {
        bq25895_decode_status(reg0b, &event->status);
        bq25895_decode_faults(reg0c_latched, &event->faults_latched);
        bq25895_decode_faults(reg0c, &event->faults);
    }
    return res;
}

// Interrupt handling

IRAM_ATTR static void bq25895_interrupt_handler(void* pvParameters) {
    bq25895_handle_t* handle                = (bq25895_handle_t*)pvParameters;
    BaseType_t        higher_priority_woken = pdFALSE;
    xSemaphoreGiveFromISR(handle->interrupt_semaphore, &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
}

static void bq25895_interrupt_thread_entry(void* pvParameters) {
    bq25895_handle_t* handle = (bq25895_handle_t*)pvParameters;

    while (!handle->task_stop) {
        xSemaphoreTake(handle->interrupt_semaphore, portMAX_DELAY);
        if (handle->task_stop) {
            break;
        }

        bq25895_event_t event = {0};
        xSemaphoreTake(handle->mutex, portMAX_DELAY);
        esp_err_t res = bq25895_read_event(handle, &event);
        xSemaphoreGive(handle->mutex);
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read status after interrupt: %s", esp_err_to_name(res));
            continue;
        }

        bq25895_cb_t callback = handle->interrupt_callback;
        if (callback != NULL) {
            callback(handle, &event, handle->interrupt_callback_user_data);
        }
    }

    TaskHandle_t waiter = handle->task_stop_waiter;
    if (waiter != NULL) {
        xTaskNotifyGive(waiter);
    }
    vTaskDelete(NULL);
}

// Initialization

static void bq25895_free(bq25895_handle_t* handle) {
    if (handle->interrupt_pin != GPIO_NUM_NC && handle->interrupt_semaphore != NULL) {
        gpio_isr_handler_remove(handle->interrupt_pin);
        gpio_set_intr_type(handle->interrupt_pin, GPIO_INTR_DISABLE);
    }
    if (handle->interrupt_semaphore != NULL) {
        vSemaphoreDelete(handle->interrupt_semaphore);
        handle->interrupt_semaphore = NULL;
    }
    if (handle->dev_handle != NULL) {
        i2c_master_bus_rm_device(handle->dev_handle);
        handle->dev_handle = NULL;
    }
    if (handle->mutex != NULL) {
        vSemaphoreDelete(handle->mutex);
        handle->mutex = NULL;
    }
}

esp_err_t bq25895_initialize(bq25895_handle_t* handle, i2c_master_bus_handle_t i2c_bus,
                             bq25895_config_t const* config) {
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Handle is NULL");
    ESP_RETURN_ON_FALSE(i2c_bus, ESP_ERR_INVALID_ARG, TAG, "I2C bus handle is NULL");
    ESP_RETURN_ON_FALSE(config, ESP_ERR_INVALID_ARG, TAG, "Configuration is NULL");
    ESP_RETURN_ON_FALSE(config->i2c_address < 0x80, ESP_ERR_INVALID_ARG, TAG, "Invalid I2C address");
    ESP_RETURN_ON_FALSE(config->scl_speed_hz <= BQ25895_I2C_MAX_SPEED_HZ, ESP_ERR_INVALID_ARG, TAG,
                        "I2C clock frequency above 400 kHz");
    ESP_RETURN_ON_FALSE(config->interrupt_pin == GPIO_NUM_NC || GPIO_IS_VALID_GPIO(config->interrupt_pin),
                        ESP_ERR_INVALID_ARG, TAG, "Invalid interrupt pin");

    memset(handle, 0, sizeof(bq25895_handle_t));
    handle->interrupt_pin = config->interrupt_pin;
    handle->timeout_ms    = (config->timeout_ms == 0) ? BQ25895_DEFAULT_TIMEOUT_MS : config->timeout_ms;
    uint8_t address       = (config->i2c_address == 0) ? BQ25895_I2C_ADDRESS : config->i2c_address;

    esp_err_t res = i2c_master_probe(i2c_bus, address, handle->timeout_ms);
    if (res != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }

    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = address,
        .scl_speed_hz    = (config->scl_speed_hz == 0) ? BQ25895_DEFAULT_SPEED_HZ : config->scl_speed_hz,
    };
    res = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &handle->dev_handle);
    if (res != ESP_OK) {
        handle->dev_handle = NULL;
        bq25895_free(handle);
        return res;
    }

    // Identify the device. Only read: a write would put the device in host mode.
    uint8_t reg14 = 0;
    res           = bq25895_read_reg(handle, BQ25895_REG_14, &reg14);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read part information: %s", esp_err_to_name(res));
        bq25895_free(handle);
        return res;
    }
    uint8_t part_number = (reg14 & BQ25895_REG14_PN_MASK) >> BQ25895_REG14_PN_SHIFT;
    if (part_number != BQ25895_REG14_PN_BQ25895) {
        ESP_LOGE(TAG, "Unexpected part number %u (REG14 = 0x%02X)", part_number, reg14);
        bq25895_free(handle);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (handle->interrupt_pin != GPIO_NUM_NC) {
        // INT is an open-drain output, it needs an external pull-up resistor
        gpio_config_t int_pin_cfg = {
            .pin_bit_mask = BIT64(handle->interrupt_pin),
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_NEGEDGE,
        };
        res = gpio_config(&int_pin_cfg);
        if (res != ESP_OK) {
            bq25895_free(handle);
            return res;
        }

        handle->interrupt_semaphore = xSemaphoreCreateBinary();
        if (handle->interrupt_semaphore == NULL) {
            bq25895_free(handle);
            return ESP_ERR_NO_MEM;
        }

        res = gpio_isr_handler_add(handle->interrupt_pin, bq25895_interrupt_handler, (void*)handle);
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add interrupt handler (is the GPIO ISR service installed?)");
            vSemaphoreDelete(handle->interrupt_semaphore);
            handle->interrupt_semaphore = NULL;
            bq25895_free(handle);
            return res;
        }

        uint32_t stack_size =
            (config->task_stack_size == 0) ? BQ25895_DEFAULT_TASK_STACK_SIZE : config->task_stack_size;
        if (xTaskCreate(bq25895_interrupt_thread_entry, "bq25895", stack_size, (void*)handle, config->task_priority,
                        &handle->interrupt_handler_thread) != pdPASS) {
            handle->interrupt_handler_thread = NULL;
            bq25895_free(handle);
            return ESP_ERR_NO_MEM;
        }
    }

    return ESP_OK;
}

esp_err_t bq25895_deinitialize(bq25895_handle_t* handle) {
    CHECK_HANDLE(handle);

    if (handle->interrupt_handler_thread != NULL) {
        ESP_RETURN_ON_FALSE(xTaskGetCurrentTaskHandle() != handle->interrupt_handler_thread, ESP_ERR_INVALID_STATE, TAG,
                            "Can not deinitialize from the interrupt callback");
        handle->task_stop_waiter = xTaskGetCurrentTaskHandle();
        handle->task_stop        = true;
        xSemaphoreGive(handle->interrupt_semaphore);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        handle->interrupt_handler_thread = NULL;
    }

    bq25895_free(handle);
    return ESP_OK;
}

esp_err_t bq25895_set_interrupt_callback(bq25895_handle_t* handle, bq25895_cb_t callback, void* user_data) {
    CHECK_HANDLE(handle);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    handle->interrupt_callback           = NULL;
    handle->interrupt_callback_user_data = user_data;
    handle->interrupt_callback           = callback;
    xSemaphoreGive(handle->mutex);
    if (callback != NULL && handle->interrupt_handler_thread != NULL) {
        // Report the current state once. Reading REG0C also clears faults latched before
        // initialization; until they are read the device does not signal new faults on INT.
        xSemaphoreGive(handle->interrupt_semaphore);
    }
    return ESP_OK;
}

// Status

esp_err_t bq25895_get_status(bq25895_handle_t* handle, bq25895_status_t* out_status) {
    CHECK_ARG(out_status);
    uint8_t reg0b = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, BQ25895_REG_0B, &reg0b), TAG, "Failed to read status");
    bq25895_decode_status(reg0b, out_status);
    return ESP_OK;
}

esp_err_t bq25895_get_faults(bq25895_handle_t* handle, bool current, bq25895_faults_t* out_faults) {
    CHECK_HANDLE(handle);
    CHECK_ARG(out_faults);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    uint8_t   reg0c = 0;
    esp_err_t res   = bq25895_read_reg(handle, BQ25895_REG_0C, &reg0c);
    if (res == ESP_OK && current) {
        // The first read returns the latched faults, the second read the present ones
        res = bq25895_read_reg(handle, BQ25895_REG_0C, &reg0c);
    }
    xSemaphoreGive(handle->mutex);
    ESP_RETURN_ON_ERROR(res, TAG, "Failed to read faults");
    bq25895_decode_faults(reg0c, out_faults);
    return ESP_OK;
}

esp_err_t bq25895_get_dpm_status(bq25895_handle_t* handle, bq25895_dpm_status_t* out_status) {
    CHECK_HANDLE(handle);
    CHECK_ARG(out_status);
    uint8_t values[2] = {0};  // REG13, REG14
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_read_regs(handle, BQ25895_REG_13, values, sizeof(values));
    xSemaphoreGive(handle->mutex);
    ESP_RETURN_ON_ERROR(res, TAG, "Failed to read DPM status");
    out_status->vindpm_active          = (values[0] & BQ25895_REG13_VDPM_STAT) != 0;
    out_status->iindpm_active          = (values[0] & BQ25895_REG13_IDPM_STAT) != 0;
    out_status->input_current_limit_ma = 100 + (values[0] & BQ25895_REG13_IDPM_LIM_MASK) * 50;
    out_status->ico_optimized          = (values[1] & BQ25895_REG14_ICO_OPTIMIZED) != 0;
    return ESP_OK;
}

esp_err_t bq25895_get_part_info(bq25895_handle_t* handle, bq25895_part_info_t* out_info) {
    CHECK_ARG(out_info);
    uint8_t reg14 = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, BQ25895_REG_14, &reg14), TAG, "Failed to read part information");
    out_info->part_number     = (reg14 & BQ25895_REG14_PN_MASK) >> BQ25895_REG14_PN_SHIFT;
    out_info->device_revision = reg14 & BQ25895_REG14_DEV_REV_MASK;
    out_info->ts_profile      = (reg14 & BQ25895_REG14_TS_PROFILE) != 0;
    return ESP_OK;
}

// Battery monitor (ADC)

esp_err_t bq25895_adc_start(bq25895_handle_t* handle, bool continuous) {
    uint8_t mask = BQ25895_REG02_CONV_START | BQ25895_REG02_CONV_RATE;
    return bq25895_locked_update(handle, BQ25895_REG_02, mask,
                                 continuous ? BQ25895_REG02_CONV_RATE : BQ25895_REG02_CONV_START);
}

esp_err_t bq25895_adc_stop(bq25895_handle_t* handle) {
    return bq25895_locked_update(handle, BQ25895_REG_02, BQ25895_REG02_CONV_RATE, 0);
}

esp_err_t bq25895_adc_wait(bq25895_handle_t* handle, uint32_t timeout_ms) {
    CHECK_HANDLE(handle);
    TickType_t start = xTaskGetTickCount();
    while (true) {
        uint8_t reg02 = 0;
        ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, BQ25895_REG_02, &reg02), TAG, "Failed to read ADC control");
        if ((reg02 & BQ25895_REG02_CONV_START) == 0) {
            return ESP_OK;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(BQ25895_ADC_POLL_MS));
    }
}

esp_err_t bq25895_adc_read(bq25895_handle_t* handle, bq25895_adc_values_t* out_values) {
    CHECK_HANDLE(handle);
    CHECK_ARG(out_values);
    uint8_t values[5] = {0};  // REG0E to REG12
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_read_regs(handle, BQ25895_REG_0E, values, sizeof(values));
    xSemaphoreGive(handle->mutex);
    ESP_RETURN_ON_ERROR(res, TAG, "Failed to read ADC results");
    out_values->thermal_regulation = (values[0] & BQ25895_REG0E_THERM_STAT) != 0;
    out_values->battery_voltage_mv = 2304 + (values[0] & BQ25895_REG0E_BATV_MASK) * 20;
    out_values->system_voltage_mv  = 2304 + (values[1] & BQ25895_REG0F_SYSV_MASK) * 20;
    out_values->ts_milli_percent   = 21000 + (uint32_t)(values[2] & BQ25895_REG10_TSPCT_MASK) * 465;
    out_values->vbus_good          = (values[3] & BQ25895_REG11_VBUS_GD) != 0;
    out_values->vbus_voltage_mv    = 2600 + (values[3] & BQ25895_REG11_VBUSV_MASK) * 100;
    out_values->charge_current_ma  = (values[4] & BQ25895_REG12_ICHGR_MASK) * 50;
    return ESP_OK;
}

esp_err_t bq25895_adc_measure(bq25895_handle_t* handle, bq25895_adc_values_t* out_values) {
    CHECK_HANDLE(handle);
    CHECK_ARG(out_values);
    uint8_t reg02 = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, BQ25895_REG_02, &reg02), TAG, "Failed to read ADC control");
    if ((reg02 & BQ25895_REG02_CONV_RATE) == 0) {
        // One-shot conversion; with continuous conversion active the latest results are read directly
        ESP_RETURN_ON_ERROR(bq25895_adc_start(handle, false), TAG, "Failed to start ADC conversion");
        ESP_RETURN_ON_ERROR(bq25895_adc_wait(handle, BQ25895_ADC_CONVERSION_TIME_MS + 100), TAG,
                            "ADC conversion did not finish");
    }
    return bq25895_adc_read(handle, out_values);
}

// Watchdog and register reset

esp_err_t bq25895_set_watchdog(bq25895_handle_t* handle, bq25895_watchdog_t watchdog) {
    ESP_RETURN_ON_FALSE(watchdog <= BQ25895_WATCHDOG_160S, ESP_ERR_INVALID_ARG, TAG, "Invalid watchdog setting");
    return bq25895_locked_update(handle, BQ25895_REG_07, BQ25895_REG07_WATCHDOG_MASK,
                                 (uint8_t)(watchdog << BQ25895_REG07_WATCHDOG_SHIFT));
}

esp_err_t bq25895_get_watchdog(bq25895_handle_t* handle, bq25895_watchdog_t* out_watchdog) {
    CHECK_ARG(out_watchdog);
    uint8_t reg07 = 0;
    ESP_RETURN_ON_ERROR(bq25895_locked_read(handle, BQ25895_REG_07, &reg07), TAG, "Failed to read watchdog setting");
    *out_watchdog = (bq25895_watchdog_t)((reg07 & BQ25895_REG07_WATCHDOG_MASK) >> BQ25895_REG07_WATCHDOG_SHIFT);
    return ESP_OK;
}

esp_err_t bq25895_reset_watchdog(bq25895_handle_t* handle) {
    return bq25895_set_bit(handle, BQ25895_REG_03, BQ25895_REG03_WD_RST, true);
}

esp_err_t bq25895_reset_registers(bq25895_handle_t* handle) {
    CHECK_HANDLE(handle);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_write_reg(handle, BQ25895_REG_14, BQ25895_REG14_REG_RST);
    xSemaphoreGive(handle->mutex);
    return res;
}

// Input

esp_err_t bq25895_set_hiz(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_00, BQ25895_REG00_EN_HIZ, enable);
}

esp_err_t bq25895_get_hiz(bq25895_handle_t* handle, bool* out_enabled) {
    return bq25895_get_bit(handle, BQ25895_REG_00, BQ25895_REG00_EN_HIZ, out_enabled);
}

esp_err_t bq25895_set_ilim_pin_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_00, BQ25895_REG00_EN_ILIM, enable);
}

esp_err_t bq25895_set_input_current_limit(bq25895_handle_t* handle, uint16_t current_ma) {
    return bq25895_set_field(handle, &field_iinlim, current_ma);
}

esp_err_t bq25895_get_input_current_limit(bq25895_handle_t* handle, uint16_t* out_current_ma) {
    return bq25895_get_field(handle, &field_iinlim, out_current_ma);
}

esp_err_t bq25895_set_input_voltage_limit_offset(bq25895_handle_t* handle, uint16_t offset_mv) {
    return bq25895_set_field(handle, &field_vindpm_os, offset_mv);
}

esp_err_t bq25895_set_absolute_input_voltage_limit(bq25895_handle_t* handle, bool enable, uint16_t voltage_mv) {
    if (!enable) {
        return bq25895_locked_update(handle, BQ25895_REG_0D, BQ25895_REG0D_FORCE_VINDPM, 0);
    }
    uint8_t bits = 0;
    ESP_RETURN_ON_ERROR(bq25895_field_encode(&field_vindpm, voltage_mv, &bits), TAG, "Invalid value");
    return bq25895_locked_update(handle, BQ25895_REG_0D, BQ25895_REG0D_FORCE_VINDPM | BQ25895_REG0D_VINDPM_MASK,
                                 BQ25895_REG0D_FORCE_VINDPM | bits);
}

esp_err_t bq25895_get_input_voltage_limit(bq25895_handle_t* handle, uint16_t* out_voltage_mv) {
    return bq25895_get_field(handle, &field_vindpm, out_voltage_mv);
}

// Input source detection

esp_err_t bq25895_set_auto_dpdm(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_AUTO_DPDM_EN, enable);
}

esp_err_t bq25895_set_hvdcp(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_HVDCP_EN, enable);
}

esp_err_t bq25895_set_maxcharge(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_MAXC_EN, enable);
}

esp_err_t bq25895_force_dpdm(bq25895_handle_t* handle) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_FORCE_DPDM, true);
}

esp_err_t bq25895_set_ico(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_ICO_EN, enable);
}

esp_err_t bq25895_force_ico(bq25895_handle_t* handle) {
    return bq25895_set_bit(handle, BQ25895_REG_09, BQ25895_REG09_FORCE_ICO, true);
}

// Charging

esp_err_t bq25895_set_charge_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_03, BQ25895_REG03_CHG_CONFIG, enable);
}

esp_err_t bq25895_get_charge_enabled(bq25895_handle_t* handle, bool* out_enabled) {
    return bq25895_get_bit(handle, BQ25895_REG_03, BQ25895_REG03_CHG_CONFIG, out_enabled);
}

esp_err_t bq25895_set_charge_current(bq25895_handle_t* handle, uint16_t current_ma) {
    return bq25895_set_field(handle, &field_ichg, current_ma);
}

esp_err_t bq25895_get_charge_current(bq25895_handle_t* handle, uint16_t* out_current_ma) {
    return bq25895_get_field(handle, &field_ichg, out_current_ma);
}

esp_err_t bq25895_set_precharge_current(bq25895_handle_t* handle, uint16_t current_ma) {
    return bq25895_set_field(handle, &field_iprechg, current_ma);
}

esp_err_t bq25895_set_termination_current(bq25895_handle_t* handle, uint16_t current_ma) {
    return bq25895_set_field(handle, &field_iterm, current_ma);
}

esp_err_t bq25895_set_termination_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_07, BQ25895_REG07_EN_TERM, enable);
}

esp_err_t bq25895_set_charge_voltage(bq25895_handle_t* handle, uint16_t voltage_mv) {
    return bq25895_set_field(handle, &field_vreg, voltage_mv);
}

esp_err_t bq25895_get_charge_voltage(bq25895_handle_t* handle, uint16_t* out_voltage_mv) {
    return bq25895_get_field(handle, &field_vreg, out_voltage_mv);
}

esp_err_t bq25895_set_batlowv(bq25895_handle_t* handle, bq25895_batlowv_t threshold) {
    return bq25895_set_bit(handle, BQ25895_REG_06, BQ25895_REG06_BATLOWV, threshold == BQ25895_BATLOWV_3000MV);
}

esp_err_t bq25895_set_recharge_offset(bq25895_handle_t* handle, bq25895_recharge_offset_t offset) {
    return bq25895_set_bit(handle, BQ25895_REG_06, BQ25895_REG06_VRECHG, offset == BQ25895_RECHARGE_OFFSET_200MV);
}

esp_err_t bq25895_set_minimum_system_voltage(bq25895_handle_t* handle, uint16_t voltage_mv) {
    return bq25895_set_field(handle, &field_sys_min, voltage_mv);
}

esp_err_t bq25895_get_minimum_system_voltage(bq25895_handle_t* handle, uint16_t* out_voltage_mv) {
    return bq25895_get_field(handle, &field_sys_min, out_voltage_mv);
}

esp_err_t bq25895_set_safety_timer(bq25895_handle_t* handle, bool enable, bq25895_charge_timer_t duration,
                                   bool slow_during_dpm) {
    CHECK_HANDLE(handle);
    ESP_RETURN_ON_FALSE(duration <= BQ25895_CHARGE_TIMER_20H, ESP_ERR_INVALID_ARG, TAG, "Invalid timer duration");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_update_reg(
        handle, BQ25895_REG_07, BQ25895_REG07_EN_TIMER | BQ25895_REG07_CHG_TIMER_MASK,
        (enable ? BQ25895_REG07_EN_TIMER : 0) | (uint8_t)(duration << BQ25895_REG07_CHG_TIMER_SHIFT));
    if (res == ESP_OK) {
        res = bq25895_update_reg(handle, BQ25895_REG_09, BQ25895_REG09_TMR2X_EN,
                                 slow_during_dpm ? BQ25895_REG09_TMR2X_EN : 0);
    }
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t bq25895_set_thermal_regulation(bq25895_handle_t* handle, bq25895_thermal_regulation_t threshold) {
    ESP_RETURN_ON_FALSE(threshold <= BQ25895_THERMAL_REGULATION_120C, ESP_ERR_INVALID_ARG, TAG,
                        "Invalid thermal regulation threshold");
    return bq25895_locked_update(handle, BQ25895_REG_08, BQ25895_REG08_TREG_MASK, (uint8_t)threshold);
}

esp_err_t bq25895_set_ir_compensation(bq25895_handle_t* handle, uint16_t resistance_mohm, uint16_t clamp_mv) {
    uint8_t resistance_bits = 0;
    uint8_t clamp_bits      = 0;
    ESP_RETURN_ON_ERROR(bq25895_field_encode(&field_bat_comp, resistance_mohm, &resistance_bits), TAG,
                        "Invalid IR compensation resistance");
    ESP_RETURN_ON_ERROR(bq25895_field_encode(&field_vclamp, clamp_mv, &clamp_bits), TAG,
                        "Invalid IR compensation clamp voltage");
    return bq25895_locked_update(handle, BQ25895_REG_08, BQ25895_REG08_BAT_COMP_MASK | BQ25895_REG08_VCLAMP_MASK,
                                 resistance_bits | clamp_bits);
}

esp_err_t bq25895_set_battery_load(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_03, BQ25895_REG03_BAT_LOADEN, enable);
}

esp_err_t bq25895_set_stat_pin_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_07, BQ25895_REG07_STAT_DIS, !enable);
}

// Boost (OTG) mode

esp_err_t bq25895_set_otg_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_03, BQ25895_REG03_OTG_CONFIG, enable);
}

esp_err_t bq25895_get_otg_enabled(bq25895_handle_t* handle, bool* out_enabled) {
    return bq25895_get_bit(handle, BQ25895_REG_03, BQ25895_REG03_OTG_CONFIG, out_enabled);
}

esp_err_t bq25895_set_boost_voltage(bq25895_handle_t* handle, uint16_t voltage_mv) {
    return bq25895_set_field(handle, &field_boostv, voltage_mv);
}

esp_err_t bq25895_set_boost_frequency(bq25895_handle_t* handle, bq25895_boost_frequency_t frequency) {
    return bq25895_set_bit(handle, BQ25895_REG_02, BQ25895_REG02_BOOST_FREQ,
                           frequency == BQ25895_BOOST_FREQUENCY_500KHZ);
}

esp_err_t bq25895_set_boost_temperature_thresholds(bq25895_handle_t* handle, bq25895_boost_hot_threshold_t hot,
                                                   bq25895_boost_cold_threshold_t cold) {
    ESP_RETURN_ON_FALSE(hot <= BQ25895_BOOST_HOT_DISABLED, ESP_ERR_INVALID_ARG, TAG, "Invalid hot threshold");
    ESP_RETURN_ON_FALSE(cold <= BQ25895_BOOST_COLD_THRESHOLD_80, ESP_ERR_INVALID_ARG, TAG, "Invalid cold threshold");
    return bq25895_locked_update(handle, BQ25895_REG_01, BQ25895_REG01_BHOT_MASK | BQ25895_REG01_BCOLD,
                                 (uint8_t)(hot << BQ25895_REG01_BHOT_SHIFT) |
                                     (cold == BQ25895_BOOST_COLD_THRESHOLD_80 ? BQ25895_REG01_BCOLD : 0));
}

// BATFET

esp_err_t bq25895_enter_ship_mode(bq25895_handle_t* handle, bool delayed) {
    CHECK_HANDLE(handle);
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    // Configure the delay first, so that it applies when BATFET_DIS is set
    esp_err_t res =
        bq25895_update_reg(handle, BQ25895_REG_09, BQ25895_REG09_BATFET_DLY, delayed ? BQ25895_REG09_BATFET_DLY : 0);
    if (res == ESP_OK) {
        res = bq25895_update_reg(handle, BQ25895_REG_09, BQ25895_REG09_BATFET_DIS, BQ25895_REG09_BATFET_DIS);
    }
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t bq25895_exit_ship_mode(bq25895_handle_t* handle) {
    return bq25895_set_bit(handle, BQ25895_REG_09, BQ25895_REG09_BATFET_DIS, false);
}

esp_err_t bq25895_set_batfet_reset_enabled(bq25895_handle_t* handle, bool enable) {
    return bq25895_set_bit(handle, BQ25895_REG_09, BQ25895_REG09_BATFET_RST_EN, enable);
}

// Raw register access

esp_err_t bq25895_read_register(bq25895_handle_t* handle, uint8_t reg, uint8_t* out_value) {
    ESP_RETURN_ON_FALSE(reg <= BQ25895_REG_LAST, ESP_ERR_INVALID_ARG, TAG, "Invalid register");
    CHECK_ARG(out_value);
    return bq25895_locked_read(handle, reg, out_value);
}

esp_err_t bq25895_read_registers(bq25895_handle_t* handle, uint8_t first_reg, uint8_t* out_values, size_t count) {
    CHECK_HANDLE(handle);
    CHECK_ARG(out_values);
    ESP_RETURN_ON_FALSE(count > 0 && first_reg + count - 1 <= BQ25895_REG_LAST, ESP_ERR_INVALID_ARG, TAG,
                        "Invalid register range");
    ESP_RETURN_ON_FALSE(first_reg > BQ25895_REG_0C || first_reg + count - 1 < BQ25895_REG_0C, ESP_ERR_INVALID_ARG, TAG,
                        "REG0C does not support multi-byte reads");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_read_regs(handle, first_reg, out_values, count);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t bq25895_write_register(bq25895_handle_t* handle, uint8_t reg, uint8_t value) {
    CHECK_HANDLE(handle);
    ESP_RETURN_ON_FALSE(reg <= BQ25895_REG_LAST, ESP_ERR_INVALID_ARG, TAG, "Invalid register");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = bq25895_write_reg(handle, reg, value);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t bq25895_update_register(bq25895_handle_t* handle, uint8_t reg, uint8_t mask, uint8_t value) {
    ESP_RETURN_ON_FALSE(reg <= BQ25895_REG_LAST, ESP_ERR_INVALID_ARG, TAG, "Invalid register");
    return bq25895_locked_update(handle, reg, mask, value);
}
