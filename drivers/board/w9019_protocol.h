/*
 * Wacom W9019 / W9021 (WEZ01) EMR S Pen I2C protocol parser and axis transforms.
 * Verified verbatim against SM-P613 (gta4xlvewifi) stock 4.14 and mainline 7.3 drivers:
 *   drivers/input/w9019/wacom_i2c.c, wacom_dev.h, wacom_reg.h  (W9019 @ 0x54, coord=13, query_pos=14, buf=29)
 *   drivers/input/wacom/wacom_i2c.c, wacom_dev.h, wacom_reg.h  (W9021 @ 0x56, coord=16, query_pos=16, buf=32)
 *   arch/arm64/boot/dts/samsung/gta4xlve/atoll-sec-gta4xlve-input-common.dtsi (&qupv3_se7_i2c)
 */
#ifndef HAKIOS_W9019_PROTOCOL_H
#define HAKIOS_W9019_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define W9019_I2C_ADDR                  0x54u
#define W9021_I2C_ADDR                  0x56u
#define W9019_COM_QUERY                 0x2Au
#define W9019_COM_SAMPLERATE_STOP       0x30u
#define W9019_COM_SAMPLERATE_START      0x31u
#define W9019_COM_SURVEY_EXIT           0x2Du

/* W9019 packet geometry */
#define W9019_COORD_NUM                 13u
#define W9019_RESERVED_NUM              1u
#define W9019_QUERY_NUM                 15u
#define W9019_QUERY_POS                 (W9019_COORD_NUM + W9019_RESERVED_NUM) /* 14 */
#define W9019_QUERY_BUFFER              (W9019_QUERY_POS + W9019_QUERY_NUM)    /* 29 */
#define W9019_COORD_PACKET_LEN          (W9019_COORD_NUM + 1u)                 /* 14 */

/* W9021 (WEZ01) packet geometry (COM_RESERVED_NUM = 0) */
#define W9021_COORD_NUM                 16u
#define W9021_RESERVED_NUM              0u
#define W9021_QUERY_NUM                 16u
#define W9021_QUERY_POS                 (W9021_COORD_NUM + W9021_RESERVED_NUM) /* 16 */
#define W9021_QUERY_BUFFER              (W9021_QUERY_POS + W9021_QUERY_NUM)    /* 32 */
#define W9021_COORD_PACKET_LEN          (W9021_COORD_NUM + 1u)                 /* 17 */

#define WACOM_MAX_QUERY_BUFFER          W9021_QUERY_BUFFER
#define WACOM_MAX_COORD_PACKET_LEN      W9021_COORD_PACKET_LEN

#define W9019_QUERY_HEADER_MAGIC        0x0Fu
#define W9019_MPU_W9019                 0x43u
#define W9019_MPU_W9021                 0x45u

struct wacom_chip_geom {
	const char *name;
	uint8_t     i2c_addr;
	uint8_t     coord_packet_len;
	uint8_t     query_pos;
	uint8_t     query_buf_len;
};

static const struct wacom_chip_geom wacom_sm_p613_chips[] = {
	{ "w9019", W9019_I2C_ADDR, W9019_COORD_PACKET_LEN, W9019_QUERY_POS, W9019_QUERY_BUFFER },
	{ "w9021", W9021_I2C_ADDR, W9021_COORD_PACKET_LEN, W9021_QUERY_POS, W9021_QUERY_BUFFER },
};

struct w9019_query_info {
	uint16_t max_x;
	uint16_t max_y;
	uint16_t max_pressure;
	uint16_t fw_ver;
	uint8_t  mpu_ver;
	uint8_t  bl_ver;
	uint8_t  max_tilt_x;
	uint8_t  max_tilt_y;
	uint8_t  max_height;
};

struct w9019_transform {
	int16_t  origin_x, origin_y;
	uint16_t max_x, max_y;
	bool     x_invert, y_invert, xy_switch;
};

struct w9019_sample {
	bool     in_range;      /* rdy (bit 7): pen is in hover/active range */
	bool     tip_down;      /* prox (bit 4): pen tip touching screen */
	bool     side_button;   /* stylus (bit 5): barrel button held */
	bool     eraser;        /* bit 6: eraser / rubber tool */
	int32_t  x, y;          /* transformed coordinates (0..display_max_x/y) */
	uint16_t pressure;      /* 0..4095 */
	uint8_t  height;        /* 0..255 hover distance */
	int8_t   tilt_x, tilt_y;/* -63..+63 */
};

/* Parse COM_QUERY response at the chip's query_pos offset. Returns false if header != 0x0F. */
static inline bool
wacom_parse_query_at(const uint8_t *buf, uint32_t buf_len, uint32_t query_pos, struct w9019_query_info *out)
{
	const uint8_t *q;

	if (query_pos + 14u > buf_len) {
		return false;
	}
	q = buf + query_pos;
	if (q[0] != W9019_QUERY_HEADER_MAGIC) {
		return false;
	}
	out->max_x = (uint16_t)((uint16_t)q[1] << 8 | q[2]);
	out->max_y = (uint16_t)((uint16_t)q[3] << 8 | q[4]);
	out->max_pressure = (uint16_t)((uint16_t)q[5] << 8 | q[6]);
	out->fw_ver = (uint16_t)((uint16_t)q[7] << 8 | q[8]);
	out->mpu_ver = q[9];
	out->bl_ver = q[10];
	out->max_tilt_x = q[11];
	out->max_tilt_y = q[12];
	out->max_height = q[13];
	return out->max_x != 0 && out->max_y != 0;
}

/* Parse 29-byte W9019 COM_QUERY response. */
static inline bool
w9019_parse_query(const uint8_t buf[W9019_QUERY_BUFFER], struct w9019_query_info *out)
{
	return wacom_parse_query_at(buf, W9019_QUERY_BUFFER, W9019_QUERY_POS, out);
}

/* Parse W9019 (14-byte) or W9021 (17-byte) coordinate packet (first 10 bytes identical). */
static inline bool
w9019_parse_coord(const uint8_t *data, const struct w9019_transform *tf,
    struct w9019_sample *out)
{
	int32_t x, y, lim_x, lim_y;
	int8_t tx, ty;

	out->in_range = (data[0] & 0x80u) != 0;
	out->eraser = (data[0] & 0x40u) != 0;
	out->side_button = (data[0] & 0x20u) != 0;
	out->tip_down = (data[0] & 0x10u) != 0;

	x = (int32_t)(((uint16_t)data[1] << 8) | data[2]) - tf->origin_x;
	y = (int32_t)(((uint16_t)data[3] << 8) | data[4]) - tf->origin_y;
	out->pressure = (uint16_t)(((uint16_t)(data[5] & 0x0fu) << 8) | data[6]);
	out->height = data[7];
	tx = (int8_t)data[8];
	ty = (int8_t)data[9];

	if (tf->x_invert) {
		x = (int32_t)tf->max_x - x;
		tx = (int8_t)(-tx);
	}
	if (tf->y_invert) {
		y = (int32_t)tf->max_y - y;
		ty = (int8_t)(-ty);
	}
	if (tf->xy_switch) {
		int32_t tmp = x;
		int8_t ttmp = tx;

		x = y;
		y = tmp;
		tx = ty;
		ty = ttmp;
	}
	out->x = x;
	out->y = y;
	out->tilt_x = tx;
	out->tilt_y = ty;

	if (!out->in_range) {
		out->tip_down = false;
		out->side_button = false;
		out->pressure = 0;
		out->height = 0;
		return true;
	}
	lim_x = tf->xy_switch ? (int32_t)tf->max_y : (int32_t)tf->max_x;
	lim_y = tf->xy_switch ? (int32_t)tf->max_x : (int32_t)tf->max_y;
	if (x < 0 || y < 0 || x > lim_x || y > lim_y) {
		return false;
	}
	return true;
}

static inline uint32_t
w9019_scale_coord(int32_t v, uint16_t max_val)
{
	if (max_val == 0 || v <= 0) {
		return 0;
	}
	if (v >= (int32_t)max_val) {
		return 65535u;
	}
	return (uint32_t)(((uint64_t)(uint32_t)v * 65535ULL) / max_val);
}

#endif /* HAKIOS_W9019_PROTOCOL_H */
