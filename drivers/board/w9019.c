/*
 * Wacom W9019 EMR S Pen digitizer driver for Samsung SM-P613 (gta4xlve).
 *
 * Feature: "stylus-w9019" (boot-arg stylus=1 or touchscreen=1).
 * Verified hardware from SM-P613 Linux 7.3 kernel (sm7125-samsung-gta4xlvewifi.dts,
 * gcc-sc7180.c, pinctrl-sc7180.c, drivers/input/w9019/):
 *   - QUPv3 wrap 1 SE 1 (i2c7): 0x00a84000, 400 kHz, 7-bit I2C address 0x54
 *   - GCC wrap 1 votes (0x52008): m_ahb bit 20 (0x1800c), s_ahb bit 21 (0x18010),
 *     se1 bit 23 (0x18144, cmd_rcgr 0x18148)
 *   - TLMM NORTH tile (0x03900000): GPIO 6 (SDA), GPIO 7 (SCL) func 1 (qup11_i2c),
 *     GPIO 66 (IRQ, active HIGH), GPIO 67 (FWE, low = normal mode)
 *   - AVDD supply: PM6150L L7 ("ldoc7", 3300 mV) via RPMh VRM
 *   - Axis transform: origin=(0,0), x_invert=0, y_invert=1, xy_switch=1
 *   - Posts HAKIOS_STYLUS_HOVER / DOWN / MOVE / UP over /dev/hakios-touch so
 *     libhakios26.dylib dispatches native Apple Pencil IOHIDEvent stylus events.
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
#include "cmd_db.h"
#include "rpmh.h"
#include "geni_i2c.h"
#include "w9019_protocol.h"

#define W9019_I2C7_PA           0x00a84000UL
#define W9019_TLMM_NORTH_PA     0x03900000UL
#define W9019_PIN_SDA           6u
#define W9019_PIN_SCL           7u
#define W9019_PIN_IRQ           66u
#define W9019_PIN_FWE           67u
#define W9019_PIN_FUNC_I2C      1u

#define W9019_GCC_VOTE_REG      0x52008u
#define W9019_GCC_M_AHB_BIT     (1u << 20)
#define W9019_GCC_S_AHB_BIT     (1u << 21)
#define W9019_GCC_SE1_BIT       (1u << 23)
#define W9019_GCC_M_AHB_CBCR    0x1800cu
#define W9019_GCC_S_AHB_CBCR    0x18010u
#define W9019_GCC_SE1_CBCR      0x18144u
#define W9019_GCC_SE1_CMD_RCGR  0x18148u

static struct hakios_geni_i2c w9019_i2c;
static vm_offset_t w9019_tlmm_north;
static struct w9019_transform w9019_tf;
static struct wacom_chip_geom w9019_chip;

static void
w9019_gpio_cfg(uint32_t pin, uint32_t func, bool output, bool pull_up)
{
	vm_offset_t cfg = w9019_tlmm_north + 0x1000UL * pin;
	uint32_t v = (func << 2) | (0u << 6) | (output ? (1u << 9) : 0u) | (pull_up ? 3u : 0u);

	wr(cfg, v);
}

static bool
w9019_irq_active(void)
{
	return (rd(w9019_tlmm_north + 0x1000UL * W9019_PIN_IRQ + 4) & 1u) != 0;
}

static bool
w9019_clock_wait(vm_offset_t gcc, uint32_t cbcr)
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
w9019_enable_clocks(vm_offset_t gcc)
{
	uint32_t vote = rd(gcc + W9019_GCC_VOTE_REG);

	wr(gcc + W9019_GCC_SE1_CMD_RCGR + 4, 0);
	wr(gcc + W9019_GCC_SE1_CMD_RCGR, rd(gcc + W9019_GCC_SE1_CMD_RCGR) | 1u);
	for (int i = 0; i < 200 && (rd(gcc + W9019_GCC_SE1_CMD_RCGR) & 1u); i++) {
		sleep_us(10);
	}
	wr(gcc + W9019_GCC_VOTE_REG, vote | W9019_GCC_M_AHB_BIT | W9019_GCC_S_AHB_BIT | W9019_GCC_SE1_BIT);
	return w9019_clock_wait(gcc, W9019_GCC_M_AHB_CBCR) &&
	       w9019_clock_wait(gcc, W9019_GCC_S_AHB_CBCR) &&
	       w9019_clock_wait(gcc, W9019_GCC_SE1_CBCR);
}

static void
w9019_enable_avdd(void)
{
	const struct cmd_db_header *db;
	uint32_t addr, addrs[3], vals[3];
	vm_offset_t rsc;
	const char *problem;

	if (hakios_board()->rpmh.cmd_db == 0 || hakios_board()->rpmh.rsc == 0) {
		return;
	}
	db = (const struct cmd_db_header *)ml_io_map_wcomb(hakios_board()->rpmh.cmd_db, hakios_board()->rpmh.cmd_db_size);
	if (!hakios_cmd_db_valid(db)) {
		return;
	}
	addr = hakios_cmd_db_address(db, hakios_board()->rpmh.cmd_db_size, "ldoc7");
	if (addr == 0) {
		return;
	}
	rsc = ml_io_map(hakios_board()->rpmh.rsc, 0x10000UL);
	addrs[0] = addr;        /* voltage (mV) */
	addrs[1] = addr + 8;    /* HPM mode */
	addrs[2] = addr + 4;    /* enable */
	vals[0] = 3300;
	vals[1] = 7;
	vals[2] = 1;
	problem = hakios_rpmh_send_shared(rsc, hakios_board()->rpmh.tcs_offset, addrs, vals, 3, false);
	if (problem != NULL) {
		hakios_say("w9019: ldoc7 3300 mV failed: %s\n", problem);
	} else {
		sleep_us(100000);
	}
}

static bool
w9019_i2c_recv_addr(uint8_t addr, uint8_t *buf, uint32_t len)
{
	struct hakios_geni_i2c_msg msg = { addr, true, buf, len };

	return hakios_geni_i2c_transfer(&w9019_i2c, &msg, 1) == NULL;
}

static bool
w9019_i2c_send_byte_addr(uint8_t addr, uint8_t cmd)
{
	struct hakios_geni_i2c_msg msg = { addr, false, &cmd, 1 };

	return hakios_geni_i2c_transfer(&w9019_i2c, &msg, 1) == NULL;
}

static bool
w9019_probe_chip(const struct wacom_chip_geom *chip, struct w9019_query_info *info)
{
	uint8_t buf[WACOM_MAX_QUERY_BUFFER];

	(void)w9019_i2c_send_byte_addr(chip->i2c_addr, W9019_COM_SAMPLERATE_START);
	sleep_us(50000);
	for (int attempt = 0; attempt < 5; attempt++) {
		memset(buf, 0, sizeof(buf));
		if (w9019_i2c_recv_addr(chip->i2c_addr, buf, chip->query_buf_len) &&
		    wacom_parse_query_at(buf, chip->query_buf_len, chip->query_pos, info)) {
			w9019_chip = *chip;
			return true;
		}
		sleep_us(20000);
	}
	return false;
}

static void
w9019_poll_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t raw[WACOM_MAX_COORD_PACKET_LEN];
	bool was_range = false, was_down = false;
	uint32_t last_x = 0, last_y = 0;
	uint16_t disp_max_x = w9019_tf.xy_switch ? w9019_tf.max_y : w9019_tf.max_x;
	uint16_t disp_max_y = w9019_tf.xy_switch ? w9019_tf.max_x : w9019_tf.max_y;

	thread_set_thread_name(current_thread(), "hakios-w9019");
	for (;;) {
		if (w9019_irq_active()) {
			struct w9019_sample s;

			if (w9019_i2c_recv_addr(w9019_chip.i2c_addr, raw, w9019_chip.coord_packet_len) &&
			    w9019_parse_coord(raw, &w9019_tf, &s)) {
				if (s.in_range) {
					uint32_t sx = w9019_scale_coord(s.x, disp_max_x);
					uint32_t sy = w9019_scale_coord(s.y, disp_max_y);
					uint32_t meta = hakios_stylus_pack(s.pressure, s.tilt_x, s.tilt_y,
					    s.side_button, s.eraser, s.height);
					uint32_t ev;

					if (s.tip_down) {
						ev = was_down ? HAKIOS_STYLUS_MOVE : HAKIOS_STYLUS_DOWN;
					} else if (was_down) {
						ev = HAKIOS_STYLUS_UP;
					} else {
						ev = HAKIOS_STYLUS_HOVER;
					}
					hakios_touch_post(ev, meta, sx, sy);
					last_x = sx;
					last_y = sy;
					was_range = true;
					was_down = s.tip_down;
				} else if (was_range) {
					hakios_touch_post(HAKIOS_STYLUS_UP, 0, last_x, last_y);
					was_range = false;
					was_down = false;
				}
			}
		}
		sleep_us(4000);
	}
}

void
hakios_w9019_init(void)
{
	int32_t stylus = -1, touch = 0;
	vm_offset_t gcc;
	const char *wrong;
	struct w9019_query_info info;
	thread_t th;

	if (!hakios_board_has(HAKIOS_HAS_STYLUS_W9019)) {
		return;
	}
	/* boot-arg stylus=1 enables S Pen directly; stylus=0 disables; default follows touchscreen=1 */
	(void)PE_parse_boot_argn("stylus", &stylus, sizeof(stylus));
	(void)PE_parse_boot_argn("touchscreen", &touch, sizeof(touch));
	if (stylus == 0 || (stylus < 0 && touch <= 0)) {
		return;
	}
	if (hakios_board()->clocks.gcc == 0) {
		hakios_say("w9019: no GCC base in soc.dtsi\n");
		return;
	}
	gcc = ml_io_map(hakios_board()->clocks.gcc, 0x90000);
	w9019_tlmm_north = ml_io_map(W9019_TLMM_NORTH_PA, 0x100000);
	if (gcc == 0 || w9019_tlmm_north == 0) {
		hakios_say("w9019: failed to map GCC/TLMM\n");
		return;
	}
	/* FWE low (normal operating mode), IRQ input, I2C7 SDA/SCL func 1 */
	wr(w9019_tlmm_north + 0x1000UL * W9019_PIN_FWE + 4, 0);
	w9019_gpio_cfg(W9019_PIN_FWE, 0, true, false);
	w9019_gpio_cfg(W9019_PIN_IRQ, 0, false, false);
	w9019_gpio_cfg(W9019_PIN_SDA, W9019_PIN_FUNC_I2C, false, true);
	w9019_gpio_cfg(W9019_PIN_SCL, W9019_PIN_FUNC_I2C, false, true);

	w9019_enable_avdd();
	if (!w9019_enable_clocks(gcc)) {
		hakios_say("w9019: GCC i2c7 clocks did not unhalt\n");
		return;
	}

	memset(&w9019_i2c, 0, sizeof(w9019_i2c));
	w9019_i2c.se.name = "i2c7-w9019";
	w9019_i2c.se.base = ml_io_map(W9019_I2C7_PA, GENI_SE_SIZE);
	w9019_i2c.source_hz = 19200000;
	w9019_i2c.clock_select = 0;

	wrong = hakios_geni_i2c_setup(&w9019_i2c, 400000);
	if (wrong != NULL) {
		hakios_say("w9019: i2c7 setup failed: %s\n", wrong);
		return;
	}
	bool found = false;
	for (unsigned i = 0; i < sizeof(wacom_sm_p613_chips) / sizeof(wacom_sm_p613_chips[0]); i++) {
		if (w9019_probe_chip(&wacom_sm_p613_chips[i], &info)) {
			found = true;
			break;
		}
	}
	if (!found) {
		hakios_say("w9019: Wacom EMR digitizer did not answer query at 0x%02x or 0x%02x\n",
		    W9019_I2C_ADDR, W9021_I2C_ADDR);
		return;
	}
	w9019_tf.origin_x = 0;
	w9019_tf.origin_y = 0;
	w9019_tf.max_x = info.max_x;
	w9019_tf.max_y = info.max_y;
	w9019_tf.x_invert = false;
	w9019_tf.y_invert = true;
	w9019_tf.xy_switch = true;
	hakios_say("w9019: detected %s @ 0x%02x MPU=%#04x fw=%#06x max=%ux%u pressure=%u tilt=%u/%u height=%u\n",
	    w9019_chip.name, w9019_chip.i2c_addr, info.mpu_ver, info.fw_ver, info.max_x, info.max_y,
	    info.max_pressure, info.max_tilt_x, info.max_tilt_y, info.max_height);
	if (kernel_thread_start(w9019_poll_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
