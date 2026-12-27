// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

// Driver for the Texas Instruments BQ25895 I2C controlled single cell 5A fast charger with
// power path management, USB input detection, boost (OTG) mode and a battery monitor ADC.
//
// Host mode and the watchdog
// --------------------------
// After power-on the BQ25895 runs in default mode: it charges autonomously with its
// default settings (for example a 2048 mA fast charge current). The first register write
// puts it in host mode and starts the I2C watchdog timer (40 s by default). If the timer
// expires, the device returns to default mode and resets most of its settings, including
// the charge current and voltage (see bq25895_regs.h). An application that changes these
// settings must therefore either disable the watchdog (bq25895_set_watchdog()) or reset it
// periodically (bq25895_reset_watchdog()), and should reapply its settings when
// bq25895_faults_t.watchdog reports an expiry.
//
// Value conversion
// ----------------
// Setters take values in mA, mV or mOhm. Values that are not a multiple of the register
// step are rounded down to the next lower step, so a limit is never set higher than
// requested. Values outside the range of a field return ESP_ERR_INVALID_ARG.
//
// Interrupt
// ---------
// Optionally an interrupt pin can be given. The INT output of the BQ25895 is an active-low
// 256 us pulse (open drain). The driver then runs a task which reads the status and fault
// registers after every pulse and calls the interrupt callback. The interrupt pin requires
// the GPIO ISR service to be installed (gpio_install_isr_service()) before
// bq25895_initialize() is called.
//
// All functions are thread safe. The callback runs on the task of the driver and may call
// the functions of this driver.

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "bq25895_regs.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

// Defaults
#define BQ25895_DEFAULT_SPEED_HZ        100000
#define BQ25895_DEFAULT_TIMEOUT_MS      100
#define BQ25895_DEFAULT_TASK_STACK_SIZE 4096
#define BQ25895_ADC_CONVERSION_TIME_MS  1000  // Maximum one-shot conversion time (tCONV)

// Field ranges
#define BQ25895_INPUT_CURRENT_LIMIT_MIN_MA   100
#define BQ25895_INPUT_CURRENT_LIMIT_MAX_MA   3250
#define BQ25895_VINDPM_OFFSET_MAX_MV         3100
#define BQ25895_VINDPM_MIN_MV                3900
#define BQ25895_VINDPM_MAX_MV                15300
#define BQ25895_MIN_SYSTEM_VOLTAGE_MIN_MV    3000
#define BQ25895_MIN_SYSTEM_VOLTAGE_MAX_MV    3700
#define BQ25895_CHARGE_CURRENT_MAX_MA        5056
#define BQ25895_PRECHARGE_CURRENT_MIN_MA     64
#define BQ25895_PRECHARGE_CURRENT_MAX_MA     1024
#define BQ25895_TERMINATION_CURRENT_MIN_MA   64
#define BQ25895_TERMINATION_CURRENT_MAX_MA   1024
#define BQ25895_CHARGE_VOLTAGE_MIN_MV        3840
#define BQ25895_CHARGE_VOLTAGE_MAX_MV        4608
#define BQ25895_IR_COMPENSATION_MAX_MOHM     140
#define BQ25895_IR_COMPENSATION_CLAMP_MAX_MV 224
#define BQ25895_BOOST_VOLTAGE_MIN_MV         4550
#define BQ25895_BOOST_VOLTAGE_MAX_MV         5510

// Enumerations

typedef enum {
    BQ25895_WATCHDOG_DISABLED = 0,
    BQ25895_WATCHDOG_40S      = 1,  // Default
    BQ25895_WATCHDOG_80S      = 2,
    BQ25895_WATCHDOG_160S     = 3,
} bq25895_watchdog_t;

typedef enum {
    BQ25895_CHARGE_TIMER_5H  = 0,
    BQ25895_CHARGE_TIMER_8H  = 1,
    BQ25895_CHARGE_TIMER_12H = 2,  // Default
    BQ25895_CHARGE_TIMER_20H = 3,
} bq25895_charge_timer_t;

typedef enum {
    BQ25895_THERMAL_REGULATION_60C  = 0,
    BQ25895_THERMAL_REGULATION_80C  = 1,
    BQ25895_THERMAL_REGULATION_100C = 2,
    BQ25895_THERMAL_REGULATION_120C = 3,  // Default
} bq25895_thermal_regulation_t;

typedef enum {
    BQ25895_BATLOWV_2800MV = 0,
    BQ25895_BATLOWV_3000MV = 1,  // Default
} bq25895_batlowv_t;

typedef enum {
    BQ25895_RECHARGE_OFFSET_100MV = 0,  // Default
    BQ25895_RECHARGE_OFFSET_200MV = 1,
} bq25895_recharge_offset_t;

typedef enum {
    BQ25895_BOOST_FREQUENCY_1500KHZ = 0,
    BQ25895_BOOST_FREQUENCY_500KHZ  = 1,  // Default
} bq25895_boost_frequency_t;

typedef enum {
    BQ25895_BOOST_HOT_THRESHOLD_34_75 = 0,  // VBHOT1 (default)
    BQ25895_BOOST_HOT_THRESHOLD_37_75 = 1,  // VBHOT0
    BQ25895_BOOST_HOT_THRESHOLD_31_25 = 2,  // VBHOT2
    BQ25895_BOOST_HOT_DISABLED        = 3,  // Boost mode thermal protection disabled
} bq25895_boost_hot_threshold_t;

typedef enum {
    BQ25895_BOOST_COLD_THRESHOLD_77 = 0,  // VBCOLD0 (default)
    BQ25895_BOOST_COLD_THRESHOLD_80 = 1,  // VBCOLD1
} bq25895_boost_cold_threshold_t;

typedef enum {
    BQ25895_VBUS_STATUS_NO_INPUT     = 0,
    BQ25895_VBUS_STATUS_USB_SDP      = 1,  // USB host, standard downstream port
    BQ25895_VBUS_STATUS_USB_CDP      = 2,  // USB charging downstream port (1.5 A)
    BQ25895_VBUS_STATUS_USB_DCP      = 3,  // USB dedicated charging port (3.25 A)
    BQ25895_VBUS_STATUS_HVDCP        = 4,  // Adjustable high voltage DCP, MaxCharge (1.5 A)
    BQ25895_VBUS_STATUS_UNKNOWN      = 5,  // Unknown adapter (500 mA)
    BQ25895_VBUS_STATUS_NON_STANDARD = 6,  // Non-standard adapter (1 A / 2 A / 2.1 A / 2.4 A)
    BQ25895_VBUS_STATUS_OTG          = 7,
} bq25895_vbus_status_t;

typedef enum {
    BQ25895_CHARGE_STATUS_NOT_CHARGING = 0,
    BQ25895_CHARGE_STATUS_PRE_CHARGE   = 1,  // VBAT below BATLOWV
    BQ25895_CHARGE_STATUS_FAST_CHARGE  = 2,
    BQ25895_CHARGE_STATUS_DONE         = 3,  // Charge termination done
} bq25895_charge_status_t;

typedef enum {
    BQ25895_CHARGE_FAULT_NORMAL           = 0,
    BQ25895_CHARGE_FAULT_INPUT            = 1,  // VBUS above VACOV or below VVBUSMIN (typ. 3.8 V)
    BQ25895_CHARGE_FAULT_THERMAL_SHUTDOWN = 2,
    BQ25895_CHARGE_FAULT_SAFETY_TIMER     = 3,  // Charge safety timer expired
} bq25895_charge_fault_t;

typedef enum {
    BQ25895_NTC_FAULT_NORMAL     = 0,
    BQ25895_NTC_FAULT_COLD       = 1,  // Buck (charge) mode
    BQ25895_NTC_FAULT_HOT        = 2,  // Buck (charge) mode
    BQ25895_NTC_FAULT_BOOST_COLD = 5,  // Boost mode
    BQ25895_NTC_FAULT_BOOST_HOT  = 6,  // Boost mode
} bq25895_ntc_fault_t;

// Structures

typedef struct {
    bq25895_vbus_status_t   vbus_status;    // Detected input source
    bq25895_charge_status_t charge_status;  // Charging state
    bool                    power_good;     // Input power good
    bool                    usb500;         // USB500 (true) or USB100 (false) input detected, true for non-SDP sources
    bool                    vsys_regulation;  // In minimum system voltage regulation (VBAT below SYS_MIN)
} bq25895_status_t;

typedef struct {
    bool                   watchdog;     // Watchdog timer expired, the device is in default mode
    bool                   boost;        // VBUS overloaded or overvoltage in OTG mode, or battery too low for boost
    bq25895_charge_fault_t charge;       // Charge fault
    bool                   battery_ovp;  // Battery overvoltage
    bq25895_ntc_fault_t    ntc;          // Thermistor (TS) fault, always the actual condition
} bq25895_faults_t;

typedef struct {
    uint16_t battery_voltage_mv;  // VBAT (2304 to 4848 mV)
    uint16_t system_voltage_mv;   // VSYS (2304 to 4848 mV)
    uint32_t ts_milli_percent;    // TS voltage in 0.001 % of REGN (21000 to 80055)
    uint16_t vbus_voltage_mv;     // VBUS (2600 to 15300 mV), only valid when vbus_good is set
    uint16_t charge_current_ma;   // Charge current (0 to 6350 mA), 0 when VBAT < VBATSHORT or not charging
    bool     vbus_good;           // VBUS attached
    bool     thermal_regulation;  // Device is in thermal regulation
} bq25895_adc_values_t;

typedef struct {
    bool     vindpm_active;           // Input voltage regulation (VINDPM) active
    bool     iindpm_active;           // Input current regulation (IINDPM) active
    uint16_t input_current_limit_ma;  // Input current limit in effect while ICO is enabled (100 to 3250 mA)
    bool     ico_optimized;           // Input current optimizer found the maximum input current
} bq25895_dpm_status_t;

typedef struct {
    uint8_t part_number;      // PN field, BQ25895_REG14_PN_BQ25895 (0b111) for the BQ25895
    uint8_t device_revision;  // DEV_REV field
    bool    ts_profile;       // TS_PROFILE field
} bq25895_part_info_t;

// Interrupt event, passed to the interrupt callback
typedef struct {
    bq25895_status_t status;          // Status at the time of the event
    bq25895_faults_t faults_latched;  // Faults since the previous read of the fault register (first read)
    bq25895_faults_t faults;          // Faults at the time of the event (second read)
} bq25895_event_t;

struct bq25895_handle;

typedef void (*bq25895_cb_t)(struct bq25895_handle* handle, bq25895_event_t const* event, void* user_data);

typedef struct {
    uint8_t     i2c_address;      // 7-bit I2C address (0: BQ25895_I2C_ADDRESS, 0x6A)
    uint32_t    scl_speed_hz;     // I2C clock frequency, at most 400 kHz (0: BQ25895_DEFAULT_SPEED_HZ)
    int         timeout_ms;       // I2C transaction timeout (0: BQ25895_DEFAULT_TIMEOUT_MS, -1: wait forever)
    gpio_num_t  interrupt_pin;    // GPIO connected to the INT output, or GPIO_NUM_NC to not use the interrupt
    UBaseType_t task_priority;    // Priority of the interrupt handling task
    uint32_t    task_stack_size;  // Stack size of the interrupt handling task (0: BQ25895_DEFAULT_TASK_STACK_SIZE)
} bq25895_config_t;

typedef struct bq25895_handle {
    // Configuration
    i2c_master_dev_handle_t dev_handle;
    gpio_num_t              interrupt_pin;
    int                     timeout_ms;

    // State
    SemaphoreHandle_t mutex;
    SemaphoreHandle_t interrupt_semaphore;
    TaskHandle_t      interrupt_handler_thread;
    volatile bool     task_stop;         // Set by bq25895_deinitialize() to stop the interrupt task
    TaskHandle_t      task_stop_waiter;  // Task notified when the interrupt task has stopped

    // Callback
    bq25895_cb_t volatile interrupt_callback;
    void* volatile interrupt_callback_user_data;
} bq25895_handle_t;

// Initialization

/// @brief Initialize the driver for a BQ25895 on an I2C bus
/// The device registers are not changed: the device stays in default mode until the first write.
/// @param handle Handle to initialize, must stay valid until bq25895_deinitialize() is called
/// @param i2c_bus I2C bus the device is connected to
/// @param config Configuration
/// @return ESP_OK on success, ESP_ERR_NOT_FOUND if the device does not respond,
///         ESP_ERR_INVALID_RESPONSE if the part number is not that of a BQ25895
esp_err_t bq25895_initialize(bq25895_handle_t* handle, i2c_master_bus_handle_t i2c_bus, bq25895_config_t const* config);

/// @brief Stop the interrupt task and release the I2C device and GPIO
esp_err_t bq25895_deinitialize(bq25895_handle_t* handle);

/// @brief Set the function called after an interrupt pulse of the device
/// When an interrupt pin is configured, setting a callback also triggers one immediate call
/// with the current state (this reads REG0C, clearing faults latched before initialization).
/// Without an interrupt pin the callback is never called.
esp_err_t bq25895_set_interrupt_callback(bq25895_handle_t* handle, bq25895_cb_t callback, void* user_data);

// Status

/// @brief Read the system status register (REG0B)
esp_err_t bq25895_get_status(bq25895_handle_t* handle, bq25895_status_t* out_status);

/// @brief Read the fault register (REG0C)
/// @param current false: return the faults latched since the previous read (single read),
///                true: return the present faults (two consecutive reads)
esp_err_t bq25895_get_faults(bq25895_handle_t* handle, bool current, bq25895_faults_t* out_faults);

/// @brief Read the input DPM status (REG13) and ICO status (REG14)
esp_err_t bq25895_get_dpm_status(bq25895_handle_t* handle, bq25895_dpm_status_t* out_status);

/// @brief Read the part information (REG14)
esp_err_t bq25895_get_part_info(bq25895_handle_t* handle, bq25895_part_info_t* out_info);

// Battery monitor (ADC)

/// @brief Start a one-shot conversion (continuous = false) or continuous conversion every second
/// (continuous = true). Continuous conversion keeps REGN on and increases the quiescent current.
esp_err_t bq25895_adc_start(bq25895_handle_t* handle, bool continuous);

/// @brief Stop continuous conversion
esp_err_t bq25895_adc_stop(bq25895_handle_t* handle);

/// @brief Wait until a running conversion has finished (CONV_START cleared)
/// @return ESP_ERR_TIMEOUT if the conversion did not finish within timeout_ms
esp_err_t bq25895_adc_wait(bq25895_handle_t* handle, uint32_t timeout_ms);

/// @brief Read the results of the last conversion (REG0E to REG12)
esp_err_t bq25895_adc_read(bq25895_handle_t* handle, bq25895_adc_values_t* out_values);

/// @brief Start a one-shot conversion, wait for it (at most BQ25895_ADC_CONVERSION_TIME_MS) and read the results
esp_err_t bq25895_adc_measure(bq25895_handle_t* handle, bq25895_adc_values_t* out_values);

// Watchdog and register reset

/// @brief Configure the I2C watchdog timer
esp_err_t bq25895_set_watchdog(bq25895_handle_t* handle, bq25895_watchdog_t watchdog);

/// @brief Get the I2C watchdog timer setting
esp_err_t bq25895_get_watchdog(bq25895_handle_t* handle, bq25895_watchdog_t* out_watchdog);

/// @brief Reset the I2C watchdog timer (keeps the device in host mode)
esp_err_t bq25895_reset_watchdog(bq25895_handle_t* handle);

/// @brief Reset all registers to their default values and reset the safety timer
esp_err_t bq25895_reset_registers(bq25895_handle_t* handle);

// Input

/// @brief Enable high impedance mode (input disconnected, system powered from the battery)
esp_err_t bq25895_set_hiz(bq25895_handle_t* handle, bool enable);
esp_err_t bq25895_get_hiz(bq25895_handle_t* handle, bool* out_enabled);

/// @brief Enable the current limit set by the resistor on the ILIM pin (the lower of both limits applies)
esp_err_t bq25895_set_ilim_pin_enabled(bq25895_handle_t* handle, bool enable);

/// @brief Set the input current limit (100 to 3250 mA, 50 mA steps)
/// The device overwrites this limit after input source detection.
esp_err_t bq25895_set_input_current_limit(bq25895_handle_t* handle, uint16_t current_ma);
esp_err_t bq25895_get_input_current_limit(bq25895_handle_t* handle, uint16_t* out_current_ma);

/// @brief Set the relative input voltage limit offset (0 to 3100 mV, 100 mV steps)
esp_err_t bq25895_set_input_voltage_limit_offset(bq25895_handle_t* handle, uint16_t offset_mv);

/// @brief Use an absolute input voltage limit (3900 to 15300 mV, 100 mV steps) instead of the relative one
/// @param enable false: use the relative threshold again (voltage_mv is ignored)
esp_err_t bq25895_set_absolute_input_voltage_limit(bq25895_handle_t* handle, bool enable, uint16_t voltage_mv);

/// @brief Read the absolute input voltage limit in effect (REG0D)
esp_err_t bq25895_get_input_voltage_limit(bq25895_handle_t* handle, uint16_t* out_voltage_mv);

// Input source detection

/// @brief Enable automatic D+/D- detection when VBUS is plugged in
esp_err_t bq25895_set_auto_dpdm(bq25895_handle_t* handle, bool enable);

/// @brief Enable the high voltage DCP handshake
esp_err_t bq25895_set_hvdcp(bq25895_handle_t* handle, bool enable);

/// @brief Enable the MaxCharge handshake
esp_err_t bq25895_set_maxcharge(bq25895_handle_t* handle, bool enable);

/// @brief Force D+/D- detection now
esp_err_t bq25895_force_dpdm(bq25895_handle_t* handle);

/// @brief Enable the input current optimizer
esp_err_t bq25895_set_ico(bq25895_handle_t* handle, bool enable);

/// @brief Force the input current optimizer to start
esp_err_t bq25895_force_ico(bq25895_handle_t* handle);

// Charging

/// @brief Enable or disable charging (CHG_CONFIG)
esp_err_t bq25895_set_charge_enabled(bq25895_handle_t* handle, bool enable);
esp_err_t bq25895_get_charge_enabled(bq25895_handle_t* handle, bool* out_enabled);

/// @brief Set the fast charge current limit (0 to 5056 mA, 64 mA steps, 0 disables charging)
esp_err_t bq25895_set_charge_current(bq25895_handle_t* handle, uint16_t current_ma);
esp_err_t bq25895_get_charge_current(bq25895_handle_t* handle, uint16_t* out_current_ma);

/// @brief Set the precharge current limit (64 to 1024 mA, 64 mA steps)
esp_err_t bq25895_set_precharge_current(bq25895_handle_t* handle, uint16_t current_ma);

/// @brief Set the termination current (64 to 1024 mA, 64 mA steps)
esp_err_t bq25895_set_termination_current(bq25895_handle_t* handle, uint16_t current_ma);

/// @brief Enable charge termination
esp_err_t bq25895_set_termination_enabled(bq25895_handle_t* handle, bool enable);

/// @brief Set the charge voltage limit (3840 to 4608 mV, 16 mV steps)
esp_err_t bq25895_set_charge_voltage(bq25895_handle_t* handle, uint16_t voltage_mv);
esp_err_t bq25895_get_charge_voltage(bq25895_handle_t* handle, uint16_t* out_voltage_mv);

/// @brief Set the precharge to fast charge threshold
esp_err_t bq25895_set_batlowv(bq25895_handle_t* handle, bq25895_batlowv_t threshold);

/// @brief Set the battery recharge threshold below the charge voltage limit
esp_err_t bq25895_set_recharge_offset(bq25895_handle_t* handle, bq25895_recharge_offset_t offset);

/// @brief Set the minimum system voltage (3000 to 3700 mV, 100 mV steps)
esp_err_t bq25895_set_minimum_system_voltage(bq25895_handle_t* handle, uint16_t voltage_mv);
esp_err_t bq25895_get_minimum_system_voltage(bq25895_handle_t* handle, uint16_t* out_voltage_mv);

/// @brief Configure the charge safety timer
/// @param slow_during_dpm Count at half rate during input DPM or thermal regulation (TMR2X_EN)
esp_err_t bq25895_set_safety_timer(bq25895_handle_t* handle, bool enable, bq25895_charge_timer_t duration,
                                   bool slow_during_dpm);

/// @brief Set the thermal regulation threshold
esp_err_t bq25895_set_thermal_regulation(bq25895_handle_t* handle, bq25895_thermal_regulation_t threshold);

/// @brief Configure IR compensation (0 to 140 mOhm, 20 mOhm steps; clamp 0 to 224 mV, 32 mV steps)
esp_err_t bq25895_set_ir_compensation(bq25895_handle_t* handle, uint16_t resistance_mohm, uint16_t clamp_mv);

/// @brief Enable the battery load (IBATLOAD)
esp_err_t bq25895_set_battery_load(bq25895_handle_t* handle, bool enable);

/// @brief Enable the STAT pin function
esp_err_t bq25895_set_stat_pin_enabled(bq25895_handle_t* handle, bool enable);

// Boost (OTG) mode

/// @brief Enable boost (OTG) mode: VBUS is powered from the battery
esp_err_t bq25895_set_otg_enabled(bq25895_handle_t* handle, bool enable);
esp_err_t bq25895_get_otg_enabled(bq25895_handle_t* handle, bool* out_enabled);

/// @brief Set the boost voltage (4550 to 5510 mV, 64 mV steps)
esp_err_t bq25895_set_boost_voltage(bq25895_handle_t* handle, uint16_t voltage_mv);

/// @brief Set the boost switching frequency (ignored by the device while OTG is enabled)
esp_err_t bq25895_set_boost_frequency(bq25895_handle_t* handle, bq25895_boost_frequency_t frequency);

/// @brief Set the boost mode temperature thresholds
esp_err_t bq25895_set_boost_temperature_thresholds(bq25895_handle_t* handle, bq25895_boost_hot_threshold_t hot,
                                                   bq25895_boost_cold_threshold_t cold);

// BATFET

/// @brief Enter ship mode: turn the BATFET off, disconnecting the battery from the system
/// Without a charger connected this removes system power. The BATFET turns on again when the
/// QON pin is held low for tSHIPMODE or when VBUS is plugged in.
/// @param delayed false: immediately, true: after tSM_DLY (10 to 15 s)
esp_err_t bq25895_enter_ship_mode(bq25895_handle_t* handle, bool delayed);

/// @brief Allow the BATFET to turn on again (clears BATFET_DIS)
esp_err_t bq25895_exit_ship_mode(bq25895_handle_t* handle);

/// @brief Enable the full system reset when the QON pin is held low for tQON_RST without VBUS
esp_err_t bq25895_set_batfet_reset_enabled(bq25895_handle_t* handle, bool enable);

// Raw register access

/// @brief Read a register (BQ25895_REG_*)
/// Reading REG0C clears the latched faults.
esp_err_t bq25895_read_register(bq25895_handle_t* handle, uint8_t reg, uint8_t* out_value);

/// @brief Read consecutive registers in one transaction (the range must not include REG0C)
esp_err_t bq25895_read_registers(bq25895_handle_t* handle, uint8_t first_reg, uint8_t* out_values, size_t count);

/// @brief Write a register (BQ25895_REG_*)
esp_err_t bq25895_write_register(bq25895_handle_t* handle, uint8_t reg, uint8_t value);

/// @brief Change the bits in mask of a register to the corresponding bits of value (read-modify-write)
esp_err_t bq25895_update_register(bq25895_handle_t* handle, uint8_t reg, uint8_t mask, uint8_t value);

#ifdef __cplusplus
}
#endif
