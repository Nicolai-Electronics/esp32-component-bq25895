// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

// Register map of the Texas Instruments BQ25895 I2C controlled single cell 5A fast charger
// (datasheet SLUSC88C, section 8.4 "Register Maps")
//
// Reset column of the datasheet: fields marked "W" below are also reset to their default
// value when the I2C watchdog timer expires (the device then returns to default mode).

#pragma once

#define BQ25895_I2C_ADDRESS      0x6A
#define BQ25895_I2C_MAX_SPEED_HZ 400000

// Register addresses
#define BQ25895_REG_00 0x00  // Input source control
#define BQ25895_REG_01 0x01  // Boost temperature thresholds, input voltage limit offset
#define BQ25895_REG_02 0x02  // ADC control, input source detection
#define BQ25895_REG_03 0x03  // Watchdog reset, OTG, charge enable, minimum system voltage
#define BQ25895_REG_04 0x04  // Fast charge current
#define BQ25895_REG_05 0x05  // Precharge and termination current
#define BQ25895_REG_06 0x06  // Charge voltage, precharge and recharge thresholds
#define BQ25895_REG_07 0x07  // Termination, STAT pin, watchdog, safety timer
#define BQ25895_REG_08 0x08  // IR compensation, thermal regulation
#define BQ25895_REG_09 0x09  // ICO, safety timer slowdown, BATFET control, current pulse control
#define BQ25895_REG_0A 0x0A  // Boost voltage
#define BQ25895_REG_0B 0x0B  // System status (read only)
#define BQ25895_REG_0C 0x0C  // Fault status (read only, latched, no multi-byte access)
#define BQ25895_REG_0D 0x0D  // Absolute VINDPM threshold
#define BQ25895_REG_0E 0x0E  // Thermal regulation status, battery voltage ADC (read only)
#define BQ25895_REG_0F 0x0F  // System voltage ADC (read only)
#define BQ25895_REG_10 0x10  // TS voltage ADC (read only)
#define BQ25895_REG_11 0x11  // VBUS good status, VBUS voltage ADC (read only)
#define BQ25895_REG_12 0x12  // Charge current ADC (read only)
#define BQ25895_REG_13 0x13  // Input DPM status, effective input current limit (read only)
#define BQ25895_REG_14 0x14  // Register reset, ICO status, part information

#define BQ25895_REG_LAST BQ25895_REG_14

// REG00
#define BQ25895_REG00_EN_HIZ      (1 << 7)  // W: high impedance mode
#define BQ25895_REG00_EN_ILIM     (1 << 6)  // W: ILIM pin current limit enable
#define BQ25895_REG00_IINLIM_MASK 0x3F      // Input current limit, 100 mA + 50 mA/LSB

// REG01
#define BQ25895_REG01_BHOT_MASK      0xC0  // W: boost mode hot temperature threshold
#define BQ25895_REG01_BHOT_SHIFT     6
#define BQ25895_REG01_BCOLD          (1 << 5)  // W: boost mode cold temperature threshold
#define BQ25895_REG01_VINDPM_OS_MASK 0x1F      // Input voltage limit offset, 100 mV/LSB

// REG02
#define BQ25895_REG02_CONV_START   (1 << 7)  // W: start ADC conversion, high while converting
#define BQ25895_REG02_CONV_RATE    (1 << 6)  // W: 1 s continuous ADC conversion
#define BQ25895_REG02_BOOST_FREQ   (1 << 5)  // W: 0 = 1.5 MHz, 1 = 500 kHz
#define BQ25895_REG02_ICO_EN       (1 << 4)  // Input current optimizer enable
#define BQ25895_REG02_HVDCP_EN     (1 << 3)  // High voltage DCP handshake enable
#define BQ25895_REG02_MAXC_EN      (1 << 2)  // MaxCharge handshake enable
#define BQ25895_REG02_FORCE_DPDM   (1 << 1)  // W: force D+/D- detection
#define BQ25895_REG02_AUTO_DPDM_EN (1 << 0)  // Automatic D+/D- detection when VBUS is plugged in

// REG03
#define BQ25895_REG03_BAT_LOADEN    (1 << 7)  // W: battery load enable
#define BQ25895_REG03_WD_RST        (1 << 6)  // W: I2C watchdog timer reset
#define BQ25895_REG03_OTG_CONFIG    (1 << 5)  // W: boost (OTG) mode enable
#define BQ25895_REG03_CHG_CONFIG    (1 << 4)  // W: charge enable
#define BQ25895_REG03_SYS_MIN_MASK  0x0E      // Minimum system voltage, 3.0 V + 100 mV/LSB
#define BQ25895_REG03_SYS_MIN_SHIFT 1

// REG04
#define BQ25895_REG04_EN_PUMPX  (1 << 7)  // W: current pulse control enable
#define BQ25895_REG04_ICHG_MASK 0x7F      // W: fast charge current, 64 mA/LSB, 0 disables charging
#define BQ25895_REG04_ICHG_MAX  0x4F      // 5056 mA, higher values are clamped by the device

// REG05
#define BQ25895_REG05_IPRECHG_MASK  0xF0  // W: precharge current, 64 mA + 64 mA/LSB
#define BQ25895_REG05_IPRECHG_SHIFT 4
#define BQ25895_REG05_ITERM_MASK    0x0F  // W: termination current, 64 mA + 64 mA/LSB

// REG06
#define BQ25895_REG06_VREG_MASK  0xFC  // W: charge voltage, 3.840 V + 16 mV/LSB
#define BQ25895_REG06_VREG_SHIFT 2
#define BQ25895_REG06_VREG_MAX   0x30      // 4.608 V, higher values are clamped by the device
#define BQ25895_REG06_BATLOWV    (1 << 1)  // W: precharge to fast charge threshold, 0 = 2.8 V, 1 = 3.0 V
#define BQ25895_REG06_VRECHG     (1 << 0)  // W: recharge threshold, 0 = 100 mV, 1 = 200 mV below VREG

// REG07
#define BQ25895_REG07_EN_TERM         (1 << 7)  // W: charge termination enable
#define BQ25895_REG07_STAT_DIS        (1 << 6)  // W: STAT pin disable
#define BQ25895_REG07_WATCHDOG_MASK   0x30      // W: watchdog timer, 00 = off, 01 = 40 s, 10 = 80 s, 11 = 160 s
#define BQ25895_REG07_WATCHDOG_SHIFT  4
#define BQ25895_REG07_EN_TIMER        (1 << 3)  // W: charge safety timer enable
#define BQ25895_REG07_CHG_TIMER_MASK  0x06      // W: fast charge timer, 00 = 5 h, 01 = 8 h, 10 = 12 h, 11 = 20 h
#define BQ25895_REG07_CHG_TIMER_SHIFT 1

// REG08
#define BQ25895_REG08_BAT_COMP_MASK  0xE0  // W: IR compensation resistor, 20 mOhm/LSB
#define BQ25895_REG08_BAT_COMP_SHIFT 5
#define BQ25895_REG08_VCLAMP_MASK    0x1C  // W: IR compensation voltage clamp, 32 mV/LSB
#define BQ25895_REG08_VCLAMP_SHIFT   2
#define BQ25895_REG08_TREG_MASK      0x03  // W: thermal regulation, 00 = 60, 01 = 80, 10 = 100, 11 = 120 degrees C

// REG09
#define BQ25895_REG09_FORCE_ICO     (1 << 7)  // W: force input current optimizer
#define BQ25895_REG09_TMR2X_EN      (1 << 6)  // W: slow safety timer 2x during DPM or thermal regulation
#define BQ25895_REG09_BATFET_DIS    (1 << 5)  // Force BATFET off (ship mode)
#define BQ25895_REG09_BATFET_DLY    (1 << 3)  // Delay BATFET off by tSM_DLY (10 to 15 s)
#define BQ25895_REG09_BATFET_RST_EN (1 << 2)  // BATFET full system reset enable (QON held low)
#define BQ25895_REG09_PUMPX_UP      (1 << 1)  // W: current pulse control voltage up
#define BQ25895_REG09_PUMPX_DN      (1 << 0)  // W: current pulse control voltage down

// REG0A
#define BQ25895_REG0A_BOOSTV_MASK  0xF0  // W: boost voltage, 4.55 V + 64 mV/LSB
#define BQ25895_REG0A_BOOSTV_SHIFT 4

// REG0B (read only)
#define BQ25895_REG0B_VBUS_STAT_MASK  0xE0
#define BQ25895_REG0B_VBUS_STAT_SHIFT 5
#define BQ25895_REG0B_CHRG_STAT_MASK  0x18
#define BQ25895_REG0B_CHRG_STAT_SHIFT 3
#define BQ25895_REG0B_PG_STAT         (1 << 2)
#define BQ25895_REG0B_SDP_STAT        (1 << 1)
#define BQ25895_REG0B_VSYS_STAT       (1 << 0)

// REG0C (read only, latched: the first read returns the faults since the previous read)
#define BQ25895_REG0C_WATCHDOG_FAULT   (1 << 7)
#define BQ25895_REG0C_BOOST_FAULT      (1 << 6)
#define BQ25895_REG0C_CHRG_FAULT_MASK  0x30
#define BQ25895_REG0C_CHRG_FAULT_SHIFT 4
#define BQ25895_REG0C_BAT_FAULT        (1 << 3)
#define BQ25895_REG0C_NTC_FAULT_MASK   0x07

// REG0D
#define BQ25895_REG0D_FORCE_VINDPM (1 << 7)  // Use the absolute VINDPM threshold
#define BQ25895_REG0D_VINDPM_MASK  0x7F      // Absolute VINDPM threshold, 2.6 V + 100 mV/LSB
#define BQ25895_REG0D_VINDPM_MIN   0x0D      // 3.9 V, lower values are clamped by the device

// REG0E to REG12 (read only, battery monitor)
#define BQ25895_REG0E_THERM_STAT (1 << 7)
#define BQ25895_REG0E_BATV_MASK  0x7F  // 2.304 V + 20 mV/LSB
#define BQ25895_REG0F_SYSV_MASK  0x7F  // 2.304 V + 20 mV/LSB
#define BQ25895_REG10_TSPCT_MASK 0x7F  // 21 % + 0.465 %/LSB of REGN
#define BQ25895_REG11_VBUS_GD    (1 << 7)
#define BQ25895_REG11_VBUSV_MASK 0x7F  // 2.6 V + 100 mV/LSB
#define BQ25895_REG12_ICHGR_MASK 0x7F  // 50 mA/LSB

// REG13 (read only)
#define BQ25895_REG13_VDPM_STAT     (1 << 7)
#define BQ25895_REG13_IDPM_STAT     (1 << 6)
#define BQ25895_REG13_IDPM_LIM_MASK 0x3F  // 100 mA + 50 mA/LSB

// REG14
#define BQ25895_REG14_REG_RST       (1 << 7)  // Reset all registers to their default value
#define BQ25895_REG14_ICO_OPTIMIZED (1 << 6)
#define BQ25895_REG14_PN_MASK       0x38
#define BQ25895_REG14_PN_SHIFT      3
#define BQ25895_REG14_PN_BQ25895    0x07
#define BQ25895_REG14_TS_PROFILE    (1 << 2)
#define BQ25895_REG14_DEV_REV_MASK  0x03
