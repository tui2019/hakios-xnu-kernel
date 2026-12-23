/*
 * Silicon Mitus SM5714 fuel gauge and charger register map and integer conversions.
 * Verified verbatim against SM-P613 (gta4xlvewifi) mainline Linux 7.3 drivers:
 *   drivers/power/supply/sm5714-fg.c
 *   drivers/power/supply/sm5714-charger.c
 */
#ifndef HAKIOS_SM5714_FG_CORE_H
#define HAKIOS_SM5714_FG_CORE_H

#include <stdint.h>

/* I2C 7-bit addresses on SM-P613 i2c4 (0x00890000) */
#define SM5714_FG_I2C_ADDR              0x71
#define SM5714_CHG_I2C_ADDR             0x49

/* SM5714 Fuel Gauge direct 16-bit LE registers */
#define SM5714_FG_REG_DEVICE_ID         0x00
#define SM5714_FG_REG_SYSTEM_STATUS     0x10
#define SM5714_FG_REG_AUX_STAT          0x22
#define SM5714_FG_REG_SRAM_RADDR        0x8C
#define SM5714_FG_REG_SRAM_RDATA        0x8D

/* SM5714 Fuel Gauge indirect SRAM addresses */
#define SM5714_FG_SRAM_SOC              0x0000
#define SM5714_FG_SRAM_OCV              0x0001
#define SM5714_FG_SRAM_VBAT             0x0003
#define SM5714_FG_SRAM_VSYS             0x0004
#define SM5714_FG_SRAM_CURRENT          0x0005
#define SM5714_FG_SRAM_TEMPERATURE      0x0007

/* SM5714 Charger 8-bit status registers */
#define SM5714_CHG_REG_STATUS1          0x0D
#define SM5714_CHG_REG_STATUS2          0x0E

#define SM5714_CHG_ST1_VBUSPOK          (1u << 0)
#define SM5714_CHG_ST2_CHARGING         (1u << 3)
#define SM5714_CHG_ST2_DONE             (1u << 5)

/* Linux POWER_SUPPLY_STATUS_* values expected by hakios_battery_state */
#define SM5714_PSY_CHARGING             1
#define SM5714_PSY_DISCHARGING          2
#define SM5714_PSY_NOT_CHARGING         3
#define SM5714_PSY_FULL                 4

/* State of charge in hundredths of a percent (0..10000); raw is Q8.8 percent */
static inline int32_t
sm5714_soc_hundredths(uint16_t raw)
{
	int32_t h = (int32_t)(((uint32_t)raw * 100u) >> 8);

	if (h < 0) {
		return 0;
	}
	if (h > 10000) {
		return 10000;
	}
	return h;
}

/* Battery voltage in millivolts (2700 mV offset, sign bit 15) */
static inline int32_t
sm5714_vbat_mv(uint16_t raw)
{
	if (raw & 0x8000u) {
		return 2700 - (int32_t)(((uint32_t)(raw & 0x7fffu) * 10u) / 109u);
	}
	return 2700 + (int32_t)(((uint32_t)raw * 10u) / 109u);
}

/* Open-circuit voltage in millivolts */
static inline int32_t
sm5714_ocv_mv(uint16_t raw)
{
	return (int32_t)(((uint32_t)raw * 1000u) >> 11);
}

/* Battery current in milliamps (> 0 charging, < 0 discharging) */
static inline int32_t
sm5714_current_ma(uint16_t raw, uint16_t sys_stat, uint16_t aux_stat)
{
	int32_t curr_ma;

	if (sys_stat & 0x8000u) {
		return 0;
	}
	curr_ma = (int32_t)(((uint32_t)(raw & 0x7fffu) * 1000u) / 2044u);
	if (raw & 0x8000u) {
		curr_ma = -curr_ma;
	}
	if (aux_stat & 0x0400u) {
		curr_ma = (curr_ma * 25) / 10;
	}
	return curr_ma;
}

/* Battery temperature in hundredths of a degree Celsius (matches sm5714-fg.c tenths * 10) */
static inline int32_t
sm5714_temp_hundredths(uint16_t raw)
{
	int32_t tenths = (int32_t)((((uint64_t)(raw & 0x7fffu) * 10ULL) * 2989ULL) >> 19);

	if (raw & 0x8000u) {
		tenths = -tenths;
	}
	return tenths * 10;
}

/* Charger online & Linux POWER_SUPPLY_STATUS_* from SM5714 charger STATUS1/STATUS2 */
static inline int32_t
sm5714_charger_status(uint8_t st1, uint8_t st2, int32_t *external)
{
	int32_t online = (st1 & SM5714_CHG_ST1_VBUSPOK) ? 1 : 0;

	if (external != NULL) {
		*external = online;
	}
	if (st2 & SM5714_CHG_ST2_DONE) {
		return SM5714_PSY_FULL;
	}
	if (st2 & SM5714_CHG_ST2_CHARGING) {
		return SM5714_PSY_CHARGING;
	}
	if (online) {
		return SM5714_PSY_NOT_CHARGING;
	}
	return SM5714_PSY_DISCHARGING;
}

#endif /* HAKIOS_SM5714_FG_CORE_H */
