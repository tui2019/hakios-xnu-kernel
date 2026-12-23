/*
 * Silicon Mitus SM5714 I2C fuel gauge & charger driver for Samsung SM-P613 (gta4xlve).
 *
 * Feature: "battery-sm5714" (boot-arg battery=1).
 * Verified hardware from SM-P613 Linux 7.3 kernel (sm7125-samsung-gta4xlvewifi.dts,
 * gcc-sc7180.c, pinctrl-sc7180.c, sm5714-fg.c, sm5714-charger.c):
 *   - QUPv3 wrap 0 SE 4 (i2c4): 0x00890000, 400 kHz
 *   - GCC wrap 0 votes (0x52008): m_ahb bit 6 (halt 0x17004), s_ahb bit 7 (halt 0x17008),
 *     se4 bit 14 (halt 0x174f0, cmd_rcgr 0x174f4)
 *   - TLMM WEST tile (0x03500000): GPIO 115 (SDA), GPIO 116 (SCL), func 1 (qup04_i2c)
 *   - Fuel gauge at 7-bit I2C 0x71 (16-bit LE SRAM reads via 0x8C/0x8D)
 *   - Charger at 7-bit I2C 0x49 (8-bit STATUS1 0x0D / STATUS2 0x0E)
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "time.h"
#include "log.h"
#include "geni_i2c.h"
#include "sm5714_fg_core.h"

#define SM5714_I2C4_PA          0x00890000UL
#define SM5714_TLMM_WEST_PA     0x03500000UL
#define SM5714_PIN_SDA          115u
#define SM5714_PIN_SCL          116u
#define SM5714_PIN_FUNC_I2C     1u

#define SM5714_GCC_VOTE_REG     0x52008u
#define SM5714_GCC_M_AHB_BIT    (1u << 6)
#define SM5714_GCC_S_AHB_BIT    (1u << 7)
#define SM5714_GCC_SE4_BIT      (1u << 14)
#define SM5714_GCC_M_AHB_CBCR   0x17004u
#define SM5714_GCC_S_AHB_CBCR   0x17008u
#define SM5714_GCC_SE4_CBCR     0x174f0u
#define SM5714_GCC_SE4_CMD_RCGR 0x174f4u

static struct hakios_geni_i2c sm5714_i2c;

static void
sm5714_pin_i2c(vm_offset_t tlmm_west, uint32_t pin)
{
	vm_offset_t cfg = tlmm_west + 0x1000UL * pin;
	uint32_t v = rd(cfg);

	v = (v & ~(0x3ffu)) | (SM5714_PIN_FUNC_I2C << 2) | (0u << 6) | 3u; /* func 1, 2mA, pull-up */
	wr(cfg, v);
}

static bool
sm5714_clock_wait(vm_offset_t gcc, uint32_t cbcr)
{
	for (int i = 0; i < 200; i++) {
		if ((rd(gcc + cbcr) & (1u << 31)) == 0) {
			return true;
		}
		sleep_us(50);
	}
	return false;
}

static bool
sm5714_enable_clocks(vm_offset_t gcc)
{
	uint32_t vote = rd(gcc + SM5714_GCC_VOTE_REG);

	/* Ensure SE4 RCG is clocked from XO (19.2 MHz, source 0, div 0) and updated */
	wr(gcc + SM5714_GCC_SE4_CMD_RCGR + 4, 0);
	wr(gcc + SM5714_GCC_SE4_CMD_RCGR, rd(gcc + SM5714_GCC_SE4_CMD_RCGR) | 1u);
	for (int i = 0; i < 200 && (rd(gcc + SM5714_GCC_SE4_CMD_RCGR) & 1u); i++) {
		sleep_us(10);
	}

	wr(gcc + SM5714_GCC_VOTE_REG, vote | SM5714_GCC_M_AHB_BIT | SM5714_GCC_S_AHB_BIT | SM5714_GCC_SE4_BIT);
	return sm5714_clock_wait(gcc, SM5714_GCC_M_AHB_CBCR) &&
	       sm5714_clock_wait(gcc, SM5714_GCC_S_AHB_CBCR) &&
	       sm5714_clock_wait(gcc, SM5714_GCC_SE4_CBCR);
}

static bool
sm5714_fg_read_word(uint8_t reg, uint16_t *out)
{
	uint8_t buf[2] = { 0, 0 };

	if (hakios_geni_i2c_read_reg(&sm5714_i2c, SM5714_FG_I2C_ADDR, reg, buf, 2) != NULL) {
		return false;
	}
	*out = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
	return true;
}

static bool
sm5714_fg_read_sram(uint16_t sram_addr, uint16_t *out)
{
	uint8_t addr_le[2] = { (uint8_t)(sram_addr & 0xffu), (uint8_t)(sram_addr >> 8) };

	if (hakios_geni_i2c_write_reg(&sm5714_i2c, SM5714_FG_I2C_ADDR, SM5714_FG_REG_SRAM_RADDR, addr_le, 2) != NULL) {
		return false;
	}
	return sm5714_fg_read_word(SM5714_FG_REG_SRAM_RDATA, out);
}

static void
sm5714_poll_once(bool log_line)
{
	uint16_t raw_soc = 0, raw_vbat = 0, raw_curr = 0, raw_temp = 0;
	uint16_t sys_stat = 0, aux_stat = 0;
	uint8_t chg_st1 = 0, chg_st2 = 0;
	struct hakios_battery_state st;
	int32_t vbat_mv, curr_ma, external = 0;

	if (!sm5714_fg_read_sram(SM5714_FG_SRAM_SOC, &raw_soc) ||
	    !sm5714_fg_read_sram(SM5714_FG_SRAM_VBAT, &raw_vbat) ||
	    !sm5714_fg_read_sram(SM5714_FG_SRAM_CURRENT, &raw_curr) ||
	    !sm5714_fg_read_sram(SM5714_FG_SRAM_TEMPERATURE, &raw_temp)) {
		return;
	}
	(void)sm5714_fg_read_word(SM5714_FG_REG_SYSTEM_STATUS, &sys_stat);
	(void)sm5714_fg_read_word(SM5714_FG_REG_AUX_STAT, &aux_stat);
	(void)hakios_geni_i2c_read_reg(&sm5714_i2c, SM5714_CHG_I2C_ADDR, SM5714_CHG_REG_STATUS1, &chg_st1, 1);
	(void)hakios_geni_i2c_read_reg(&sm5714_i2c, SM5714_CHG_I2C_ADDR, SM5714_CHG_REG_STATUS2, &chg_st2, 1);

	vbat_mv = sm5714_vbat_mv(raw_vbat);
	curr_ma = sm5714_current_ma(raw_curr, sys_stat, aux_stat);

	memset(&st, 0, sizeof(st));
	st.size = sizeof(st);
	st.percent_hundredths = sm5714_soc_hundredths(raw_soc);
	st.voltage_uv = vbat_mv > 0 ? vbat_mv * 1000 : 0;
	st.current_ua = curr_ma * 1000;
	st.temperature_hundredths = sm5714_temp_hundredths(raw_temp);
	st.present = 1;
	st.status = sm5714_charger_status(chg_st1, chg_st2, &external);
	st.external = external;
	st.design_uah = 7040000;        /* SM-P613 7040 mAh cell */
	hakios_battery_report(&st);

	if (log_line) {
		hakios_say("sm5714: SOC=%d.%02d%% V=%d mV I=%d mA T=%d.%02d C external=%d status=%d\n",
		    st.percent_hundredths / 100, st.percent_hundredths % 100, vbat_mv, curr_ma,
		    st.temperature_hundredths / 100,
		    (st.temperature_hundredths < 0 ? -st.temperature_hundredths : st.temperature_hundredths) % 100,
		    st.external, st.status);
	}
}

static void
sm5714_thread(__unused void *parameter, __unused wait_result_t result)
{
	thread_set_thread_name(current_thread(), "hakios-sm5714-fg");
	for (unsigned tick = 0;; tick++) {
		sm5714_poll_once(tick % 12 == 0);
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

void
hakios_sm5714_fg_init(void)
{
	uint32_t enabled = 0;
	vm_offset_t gcc, tlmm_west;
	const char *wrong;
	uint16_t dev_id = 0;
	thread_t th;

	if (!hakios_board_has(HAKIOS_HAS_BATTERY_SM5714)) {
		return;
	}
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	if (hakios_board()->clocks.gcc == 0) {
		hakios_say("sm5714: no GCC base in soc.dtsi\n");
		return;
	}
	gcc = ml_io_map(hakios_board()->clocks.gcc, 0x90000);
	tlmm_west = ml_io_map(SM5714_TLMM_WEST_PA, 0x100000);
	if (gcc == 0 || tlmm_west == 0) {
		hakios_say("sm5714: failed to map GCC/TLMM\n");
		return;
	}
	sm5714_pin_i2c(tlmm_west, SM5714_PIN_SDA);
	sm5714_pin_i2c(tlmm_west, SM5714_PIN_SCL);
	if (!sm5714_enable_clocks(gcc)) {
		hakios_say("sm5714: GCC i2c4 clocks did not unhalt\n");
		return;
	}

	memset(&sm5714_i2c, 0, sizeof(sm5714_i2c));
	sm5714_i2c.se.name = "i2c4-sm5714";
	sm5714_i2c.se.base = ml_io_map(SM5714_I2C4_PA, GENI_SE_SIZE);
	sm5714_i2c.source_hz = 19200000;
	sm5714_i2c.clock_select = 0;

	wrong = hakios_geni_i2c_setup(&sm5714_i2c, 400000);
	if (wrong != NULL) {
		hakios_say("sm5714: i2c4 setup failed: %s\n", wrong);
		return;
	}
	if (!sm5714_fg_read_word(SM5714_FG_REG_DEVICE_ID, &dev_id)) {
		hakios_say("sm5714: fuel gauge @ 0x%02x did not answer\n", SM5714_FG_I2C_ADDR);
		return;
	}
	hakios_say("sm5714: fuel gauge @ 0x%02x device_id=%#06x on i2c4; polling every 5 s\n",
	    SM5714_FG_I2C_ADDR, dev_id);
	if (kernel_thread_start(sm5714_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
