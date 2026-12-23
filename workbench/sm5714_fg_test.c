/*
 * Host unit tests for Silicon Mitus SM5714 fuel gauge & charger math (drivers/board/sm5714_fg_core.h).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board/sm5714_fg_core.h"

static int failures;

#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		failures++; \
	} \
} while (0)

static void
soc_and_voltage(void)
{
	CHECK(sm5714_soc_hundredths(0x0000) == 0, "0%%");
	CHECK(sm5714_soc_hundredths(0x3200) == 5000, "50.00%% got %d", sm5714_soc_hundredths(0x3200));
	CHECK(sm5714_soc_hundredths(0x6400) == 10000, "100.00%% got %d", sm5714_soc_hundredths(0x6400));
	CHECK(sm5714_soc_hundredths(0x7000) == 10000, "clamped above 100%%");

	/* VBAT above 2700 mV: raw=14170 -> 2700 + 141700/109 = 4000 mV */
	CHECK(sm5714_vbat_mv(14170) == 4000, "4000 mV got %d", sm5714_vbat_mv(14170));
	/* VBAT below 2700 mV: bit 15 set, raw=0x8000 | 1090 -> 2700 - 100 = 2600 mV */
	CHECK(sm5714_vbat_mv(0x8000u | 1090u) == 2600, "2600 mV got %d", sm5714_vbat_mv(0x8000u | 1090u));
	/* OCV: raw=8192 -> (8192*1000)>>11 = 4000 mV */
	CHECK(sm5714_ocv_mv(8192) == 4000, "OCV 4000 mV got %d", sm5714_ocv_mv(8192));
}

static void
current_and_temp(void)
{
	/* Charging +1000 mA: raw = 2044 */
	CHECK(sm5714_current_ma(2044, 0, 0) == 1000, "+1000 mA got %d", sm5714_current_ma(2044, 0, 0));
	/* Discharging -500 mA: bit 15 set, mag = 1022 */
	CHECK(sm5714_current_ma(0x8000u | 1022u, 0, 0) == -500, "-500 mA got %d", sm5714_current_ma(0x8000u | 1022u, 0, 0));
	/* AUX_STAT bit 10 multiplies current by 2.5x */
	CHECK(sm5714_current_ma(2044, 0, 0x0400u) == 2500, "2.5x scaling got %d", sm5714_current_ma(2044, 0, 0x0400u));
	/* SYSTEM_STATUS bit 15 zeroes current */
	CHECK(sm5714_current_ma(2044, 0x8000u, 0x0400u) == 0, "sys_stat zeroing");

	/* Temperature: raw=5263 -> ((5263*10*2989)>>19) = 300 tenths = 30.00 C */
	CHECK(sm5714_temp_hundredths(5263) == 3000, "30.00 C got %d", sm5714_temp_hundredths(5263));
	CHECK(sm5714_temp_hundredths(0x8000u | 1755u) == -1000, "-10.00 C got %d", sm5714_temp_hundredths(0x8000u | 1755u));
}

static void
charger_states(void)
{
	int32_t ext = -1;

	CHECK(sm5714_charger_status(0x00, 0x00, &ext) == SM5714_PSY_DISCHARGING && ext == 0, "discharging");
	CHECK(sm5714_charger_status(SM5714_CHG_ST1_VBUSPOK, 0x00, &ext) == SM5714_PSY_NOT_CHARGING && ext == 1, "not charging");
	CHECK(sm5714_charger_status(SM5714_CHG_ST1_VBUSPOK, SM5714_CHG_ST2_CHARGING, &ext) == SM5714_PSY_CHARGING && ext == 1, "charging");
	CHECK(sm5714_charger_status(SM5714_CHG_ST1_VBUSPOK, SM5714_CHG_ST2_DONE, &ext) == SM5714_PSY_FULL && ext == 1, "full");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "soc_and_voltage", soc_and_voltage },
		{ "current_and_temp", current_and_temp },
		{ "charger_states", charger_states },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-30s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	return 2;
}
