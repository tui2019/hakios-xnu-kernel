/*
 * Himax HX83102E SPI TDDI touchscreen driver for Samsung SM-P613 (gta4xlve).
 *
 * Feature: "touch-hx83102e" (boot-arg touchscreen=1).
 * Verified hardware from SM-P613 Linux 7.3 kernel (sm7125-samsung-gta4xlvewifi.dts,
 * gcc-sc7180.c, pinctrl-sc7180.c, himax_hx83102_spi.c):
 *   - QUPv3 wrap 1 SE 0 (spi6): 0x00a80000, SPI Mode 3 (CPOL=1, CPHA=1), 7 MHz
 *   - GCC wrap 1 votes (0x52008): m_ahb bit 20 (halt 0x1800c), s_ahb bit 21 (halt 0x18010),
 *     se0 bit 22 (halt 0x18014, cmd_rcgr 0x18018)
 *   - TLMM NORTH tile (0x03900000):
 *       GPIO 59 (MISO), 60 (MOSI), 61 (CLK) func 1 (qup10)
 *       GPIO 62 (CS, GPIO active low)
 *       GPIO  9 (IRQ, falling edge)
 *       GPIO 32 (Reset, active low)
 *   - Native panel resolution: 1200 x 2000 (BOE TV104WUM)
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
#include "hx83102e_protocol.h"

#define printf                  hakios_say
#define GENI_SPI_NAME           "hx83102e"
#define XO_HZ                   19200000u

#define HX_SPI6_PA              0x00a80000UL
#define HX_TLMM_NORTH_PA        0x03900000UL
#define HX_PIN_MISO             59u
#define HX_PIN_MOSI             60u
#define HX_PIN_CLK              61u
#define HX_PIN_CS               62u
#define HX_PIN_IRQ              9u
#define HX_PIN_RST              32u
#define HX_PIN_FUNC_SPI         1u

#define HX_GCC_VOTE_REG         0x52008u
#define HX_GCC_M_AHB_BIT        (1u << 20)
#define HX_GCC_S_AHB_BIT        (1u << 21)
#define HX_GCC_SE0_BIT          (1u << 22)
#define HX_GCC_M_AHB_CBCR       0x1800cu
#define HX_GCC_S_AHB_CBCR       0x18010u
#define HX_GCC_SE0_CBCR         0x18014u
#define HX_GCC_SE0_CMD_RCGR     0x18018u

#define HX_PANEL_MAX_X          1200u
#define HX_PANEL_MAX_Y          2000u
#define HX_SPI_HZ               7000000u

static vm_offset_t se, tlmm_north;
static uint32_t se_source_hz = XO_HZ;
static uint32_t se_clock_select = 0;

#include "geni_spi.h"

static void
hx_gpio_func(uint32_t pin, uint32_t func, bool output, bool pull_up)
{
	vm_offset_t cfg = tlmm_north + 0x1000UL * pin;
	uint32_t v = (func << 2) | (2u << 6) | (output ? (1u << 9) : 0u) | (pull_up ? 3u : 0u);

	wr(cfg, v);
}

static void
hx_gpio_set(uint32_t pin, bool high)
{
	wr(tlmm_north + 0x1000UL * pin + 4, high ? 2u : 0u);
}

static bool
hx_gpio_get(uint32_t pin)
{
	return (rd(tlmm_north + 0x1000UL * pin + 4) & 1u) != 0;
}

static bool
hx_clock_wait(vm_offset_t gcc, uint32_t cbcr)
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
hx_enable_clocks(vm_offset_t gcc)
{
	uint32_t vote = rd(gcc + HX_GCC_VOTE_REG);
	uint32_t rcg_cfg = rd(gcc + HX_GCC_SE0_CMD_RCGR + 4);
	uint32_t rcg_m = rd(gcc + HX_GCC_SE0_CMD_RCGR + 8);
	uint32_t rcg_n = rd(gcc + HX_GCC_SE0_CMD_RCGR + 12);
	uint32_t rate;

	wr(gcc + HX_GCC_VOTE_REG, vote | HX_GCC_M_AHB_BIT | HX_GCC_S_AHB_BIT | HX_GCC_SE0_BIT);
	if (!hx_clock_wait(gcc, HX_GCC_M_AHB_CBCR) ||
	    !hx_clock_wait(gcc, HX_GCC_S_AHB_CBCR) ||
	    !hx_clock_wait(gcc, HX_GCC_SE0_CBCR)) {
		return false;
	}
	rate = rcg_rate(rcg_cfg, rcg_m, rcg_n);
	se_source_hz = rate >= HX_SPI_HZ ? rate : XO_HZ;
	return true;
}

static bool
hx_bus_write(uint8_t reg, const uint8_t *data, uint32_t len)
{
	uint8_t tx[16];
	bool ok;

	if (len + 2 > sizeof(tx)) {
		return false;
	}
	tx[0] = HX83102_SPI_CMD_WRITE;
	tx[1] = reg;
	if (len != 0 && data != NULL) {
		memcpy(tx + 2, data, len);
	}
	hx_gpio_set(HX_PIN_CS, false);
	ok = geni_transfer(tx, NULL, len + 2);
	hx_gpio_set(HX_PIN_CS, true);
	return ok;
}

static bool
hx_bus_read(uint8_t reg, uint8_t *dst, uint32_t len)
{
	uint8_t tx[3 + HX83102_EVENT_LEN];
	uint8_t rx[3 + HX83102_EVENT_LEN];
	bool ok;

	if (len > HX83102_EVENT_LEN) {
		return false;
	}
	memset(tx, 0, 3 + len);
	tx[0] = HX83102_SPI_CMD_READ;
	tx[1] = reg;
	tx[2] = HX83102_SPI_DUMMY_BYTE;
	hx_gpio_set(HX_PIN_CS, false);
	ok = geni_transfer(tx, rx, 3 + len);
	hx_gpio_set(HX_PIN_CS, true);
	if (ok) {
		memcpy(dst, rx + 3, len);
	}
	return ok;
}

static bool
hx_burst_enable(bool auto_inc)
{
	uint8_t val = HX83102_AHB_CMD_CONTI;

	if (!hx_bus_write(HX83102_AHB_ADDR_CONTI, &val, 1)) {
		return false;
	}
	val = HX83102_AHB_CMD_INCR4_BASE | (auto_inc ? 1u : 0u);
	return hx_bus_write(HX83102_AHB_ADDR_INCR4, &val, 1);
}

static bool
hx_ahb_write32(uint32_t addr, uint32_t val)
{
	uint8_t buf[8];

	buf[0] = (uint8_t)(addr & 0xffu);
	buf[1] = (uint8_t)((addr >> 8) & 0xffu);
	buf[2] = (uint8_t)((addr >> 16) & 0xffu);
	buf[3] = (uint8_t)((addr >> 24) & 0xffu);
	buf[4] = (uint8_t)(val & 0xffu);
	buf[5] = (uint8_t)((val >> 8) & 0xffu);
	buf[6] = (uint8_t)((val >> 16) & 0xffu);
	buf[7] = (uint8_t)((val >> 24) & 0xffu);
	return hx_bus_write(HX83102_AHB_ADDR_BYTE_0, buf, sizeof(buf));
}

static bool
hx_ahb_read4(uint32_t addr, uint8_t dst[4])
{
	uint8_t abuf[4];
	uint8_t dir = HX83102_AHB_CMD_ACCESS_DIR_READ;

	abuf[0] = (uint8_t)(addr & 0xffu);
	abuf[1] = (uint8_t)((addr >> 8) & 0xffu);
	abuf[2] = (uint8_t)((addr >> 16) & 0xffu);
	abuf[3] = (uint8_t)((addr >> 24) & 0xffu);
	return hx_burst_enable(false) &&
	       hx_bus_write(HX83102_AHB_ADDR_BYTE_0, abuf, 4) &&
	       hx_bus_write(HX83102_AHB_ADDR_ACCESS_DIR, &dir, 1) &&
	       hx_bus_read(HX83102_AHB_ADDR_RDATA_BYTE_0, dst, 4);
}

static void
hx_reset(void)
{
	hx_gpio_set(HX_PIN_RST, false);
	sleep_us(20000);
	hx_gpio_set(HX_PIN_RST, true);
	sleep_us(50000);
}

static bool
hx_detect(uint32_t *ic_id_out)
{
	uint8_t dummy = 0, id_buf[4] = { 0 }, st[4] = { 0 };
	uint8_t psw;

	hx_reset();
	if (!hx_bus_read(HX83102_AHB_ADDR_CONTI, &dummy, 1)) {
		return false;
	}
	/* Enter safe mode briefly to read ICID reliably, then reset back to active firmware */
	for (int i = 0; i < 5; i++) {
		(void)hx_ahb_write32(HX83102_REG_FW_CTRL_ISR, HX83102_FW_STOP_CMD);
		sleep_us(10000);
		if (hx_ahb_read4(HX83102_REG_CS_CENTRAL_STATE, st) && st[0] != HX83102_STATE_ACTIVE) {
			break;
		}
	}
	for (int i = 0; i < 3; i++) {
		psw = HX83102_SAFE_MODE_PSW_LB;
		(void)hx_bus_write(HX83102_AHB_ADDR_PSW_LB, &psw, 1);
		psw = HX83102_SAFE_MODE_PSW_UB;
		(void)hx_bus_write(HX83102_AHB_ADDR_PSW_UB, &psw, 1);
	}
	for (int i = 0; i < 5; i++) {
		if (hx_ahb_read4(HX83102_REG_ICID, id_buf)) {
			uint32_t ic_id = hx83102_decode_icid(id_buf);

			if (hx83102_icid_known(ic_id)) {
				*ic_id_out = ic_id;
				hx_reset();
				return true;
			}
		}
		sleep_us(5000);
	}
	hx_reset();
	return false;
}

static void
hx_poll_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t prev_mask = 0;
	uint32_t prev_x[HX83102_MAX_POINTS] = { 0 };
	uint32_t prev_y[HX83102_MAX_POINTS] = { 0 };
	uint32_t poll_us = 8000;
	uint8_t raw[HX83102_EVENT_LEN];

	thread_set_thread_name(current_thread(), "hakios-hx83102e");
	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	if (poll_us < 1000) {
		poll_us = 1000;
	}

	for (;;) {
		if (!hx_gpio_get(HX_PIN_IRQ)) {
			struct hx83102_frame frame;

			if (hx_bus_read(HX83102_AHB_ADDR_EVENT_STACK, raw, sizeof(raw)) &&
			    hx83102_parse_event(raw, HX_PANEL_MAX_X, HX_PANEL_MAX_Y, &frame)) {
				for (uint32_t i = 0; i < HX83102_MAX_POINTS; i++) {
					bool was = (prev_mask & (1u << i)) != 0;
					bool now = (frame.active_mask & (1u << i)) != 0;

					if (now) {
						uint32_t sx = hx83102_scale_coord(frame.points[i].x, HX_PANEL_MAX_X);
						uint32_t sy = hx83102_scale_coord(frame.points[i].y, HX_PANEL_MAX_Y);

						hakios_touch_post(was ? HAKIOS_TOUCH_MOVE : HAKIOS_TOUCH_DOWN, i, sx, sy);
						prev_x[i] = sx;
						prev_y[i] = sy;
					} else if (was) {
						hakios_touch_post(HAKIOS_TOUCH_UP, i, prev_x[i], prev_y[i]);
					}
				}
				prev_mask = frame.active_mask;
			}
		}
		sleep_us(poll_us);
	}
}

void
hakios_hx83102e_init(void)
{
	int32_t asked = 0;
	vm_offset_t gcc;
	const char *wrong;
	uint32_t ic_id = 0;
	thread_t th;

	if (!hakios_board_has(HAKIOS_HAS_TOUCH_HX83102E)) {
		return;
	}
	if (!PE_parse_boot_argn("touchscreen", &asked, sizeof(asked)) || asked <= 0) {
		return;
	}
	if (hakios_board()->clocks.gcc == 0) {
		printf("hx83102e: no GCC base in soc.dtsi\n");
		return;
	}
	gcc = ml_io_map(hakios_board()->clocks.gcc, 0x90000);
	tlmm_north = ml_io_map(HX_TLMM_NORTH_PA, 0x100000);
	se = ml_io_map(HX_SPI6_PA, 0x4000);
	if (gcc == 0 || tlmm_north == 0 || se == 0) {
		printf("hx83102e: failed to map GCC/TLMM/SPI6\n");
		return;
	}

	/* Configure SPI6 pins on TLMM NORTH tile + GPIO CS 62 (high/idle), RST 32 (high), IRQ 9 (input) */
	hx_gpio_func(HX_PIN_MISO, HX_PIN_FUNC_SPI, false, false);
	hx_gpio_func(HX_PIN_MOSI, HX_PIN_FUNC_SPI, false, false);
	hx_gpio_func(HX_PIN_CLK, HX_PIN_FUNC_SPI, false, false);
	hx_gpio_set(HX_PIN_CS, true);
	hx_gpio_func(HX_PIN_CS, 0, true, false);
	hx_gpio_set(HX_PIN_RST, true);
	hx_gpio_func(HX_PIN_RST, 0, true, false);
	hx_gpio_func(HX_PIN_IRQ, 0, false, true);

	if (!hx_enable_clocks(gcc)) {
		printf("hx83102e: GCC spi6 clocks did not unhalt\n");
		return;
	}
	wrong = geni_spi_init(HX_SPI_HZ);
	if (wrong != NULL) {
		printf("hx83102e: spi6 setup failed: %s\n", wrong);
		return;
	}
	/* SM-P613 DTS explicitly specifies spi-cpol and spi-cpha (SPI Mode 3) */
	wr(SPI_CPOL, 1);
	wr(SPI_CPHA, 1);

	if (!hx_detect(&ic_id)) {
		printf("hx83102e: Himax TDDI not detected on spi6 (mode 3, %u Hz)\n", HX_SPI_HZ);
		return;
	}
	printf("hx83102e: detected IC ID 0x%06x on spi6 (%ux%u); starting touch poll thread\n",
	    ic_id, HX_PANEL_MAX_X, HX_PANEL_MAX_Y);
	if (kernel_thread_start(hx_poll_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
