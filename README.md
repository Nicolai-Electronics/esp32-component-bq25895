# BQ25895 component

This component implements a driver for the Texas Instruments BQ25895 I2C controlled single
cell 5A fast charger with power path management, USB input source detection, boost (OTG)
mode and a battery monitor ADC.

## Features

- Charge configuration: fast charge, precharge and termination current, charge voltage,
  minimum system voltage, recharge and precharge thresholds, safety timer, thermal
  regulation, IR compensation
- Input configuration: input current limit, ILIM pin, relative or absolute input voltage
  limit, high impedance mode, D+/D- detection, HVDCP and MaxCharge handshakes, input
  current optimizer
- Status, fault, input DPM and part information, decoded into structs
- Battery monitor: one-shot or continuous conversion of battery, system and VBUS voltage,
  charge current and thermistor (TS) voltage
- I2C watchdog configuration and reset, register reset
- Boost (OTG) mode configuration
- Ship mode (BATFET disable), with optional delay
- Optional interrupt handling: a task reads the status and fault registers after every pulse
  on the `INT` pin and calls a callback
- Raw register access
- Thread safe

Setters take values in mA, mV or mOhm. Values between two register steps are rounded down,
so a limit is never set higher than requested. Values outside the range of a field are
rejected with `ESP_ERR_INVALID_ARG`.

## Host mode and the watchdog

After power-on the BQ25895 charges autonomously with its default settings, including a
2048 mA fast charge current, which is too high for many small batteries. The first register
write starts the I2C watchdog timer (40 s by default). When it expires the device resets most
of its settings, including the charge current and voltage, to the defaults again.

An application that changes these settings should therefore either disable the watchdog
with `bq25895_set_watchdog(handle, BQ25895_WATCHDOG_DISABLED)`, or call
`bq25895_reset_watchdog()` periodically. In both cases it should reapply its settings when
the `watchdog` fault is reported.

`bq25895_initialize()` only reads from the device, so the device stays in default mode until
the application writes to it.

## Usage

```c
#include "bq25895.h"

static bq25895_handle_t charger;

static void on_event(bq25895_handle_t* handle, bq25895_event_t const* event, void* user_data) {
    // event->status: input source, charge state, power good
    // event->faults_latched: faults since the previous read, event->faults: present faults
    if (event->faults_latched.watchdog) {
        // Settings were reset to their defaults: configure the charger again
    }
}

void charger_init(i2c_master_bus_handle_t i2c_bus) {
    // The GPIO ISR service must be installed when an interrupt pin is used
    gpio_install_isr_service(0);

    bq25895_config_t config = {
        .i2c_address   = BQ25895_I2C_ADDRESS,
        .scl_speed_hz  = 400000,
        .interrupt_pin = GPIO_NUM_4,  // Or GPIO_NUM_NC
        .task_priority = 5,
    };
    ESP_ERROR_CHECK(bq25895_initialize(&charger, i2c_bus, &config));

    ESP_ERROR_CHECK(bq25895_set_watchdog(&charger, BQ25895_WATCHDOG_DISABLED));
    ESP_ERROR_CHECK(bq25895_set_charge_current(&charger, 1024));
    ESP_ERROR_CHECK(bq25895_set_charge_voltage(&charger, 4208));
    ESP_ERROR_CHECK(bq25895_set_minimum_system_voltage(&charger, 3300));

    ESP_ERROR_CHECK(bq25895_set_interrupt_callback(&charger, on_event, NULL));
}

void charger_print(void) {
    bq25895_adc_values_t values;
    if (bq25895_adc_measure(&charger, &values) == ESP_OK) {
        printf("VBAT %u mV, VSYS %u mV, ICHG %u mA\n", values.battery_voltage_mv, values.system_voltage_mv,
               values.charge_current_ma);
    }
}
```

The `INT` and I2C pins of the BQ25895 are open drain and need external pull-up resistors.

## Notes

- The fault register (REG0C) latches faults until it is read. `bq25895_get_faults()` with
  `current = false` returns the latched faults, with `current = true` it reads twice and
  returns the present faults. While faults are latched the device does not signal new faults
  on `INT`; setting an interrupt callback triggers an immediate read to clear them.
- REG0C does not support multi-byte reads, `bq25895_read_registers()` refuses ranges that
  include it.
- The battery monitor keeps the REGN regulator on in continuous mode, which increases the
  quiescent current. In battery only mode it only works when VBAT is above the minimum
  system voltage.

## License

This component is made available under the terms of the MIT license, see [LICENSE](LICENSE).
