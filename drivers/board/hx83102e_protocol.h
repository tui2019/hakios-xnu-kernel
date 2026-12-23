/*
 * Himax HX83102E SPI TDDI touchscreen wire framing and 80-byte Samsung event-stack parser.
 * Verified verbatim against SM-P613 (gta4xlvewifi) mainline Linux 7.3 driver:
 *   drivers/input/touchscreen/himax_hx83102_spi.c
 */
#ifndef HAKIOS_HX83102E_PROTOCOL_H
#define HAKIOS_HX83102E_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define HX83102_MAX_POINTS              10
#define HX83102_INVALID_COORD           0xffffu

/* Himax SPI transport framing (Mode 3: CPOL=1, CPHA=1, 7 MHz on SM-P613 spi6) */
#define HX83102_SPI_CMD_WRITE           0xf2u
#define HX83102_SPI_CMD_READ            0xf3u
#define HX83102_SPI_DUMMY_BYTE          0x00u

/* Himax AHB bridge registers */
#define HX83102_AHB_ADDR_BYTE_0         0x00u
#define HX83102_AHB_ADDR_RDATA_BYTE_0   0x08u
#define HX83102_AHB_ADDR_ACCESS_DIR     0x0cu
#define HX83102_AHB_ADDR_INCR4          0x0du
#define HX83102_AHB_ADDR_CONTI          0x13u
#define HX83102_AHB_ADDR_EVENT_STACK    0x30u
#define HX83102_AHB_ADDR_PSW_LB         0x31u
#define HX83102_AHB_ADDR_PSW_UB         0x32u

#define HX83102_AHB_CMD_ACCESS_DIR_READ 0x00u
#define HX83102_AHB_CMD_INCR4_BASE      0x10u
#define HX83102_AHB_CMD_CONTI           0x31u
#define HX83102_SAFE_MODE_PSW_LB        0x27u
#define HX83102_SAFE_MODE_PSW_UB        0x95u

/* HX83102E 32-bit internal registers */
#define HX83102_REG_FW_CTRL_ISR         0x9000005cu
#define HX83102_REG_CS_CENTRAL_STATE    0x900000a8u
#define HX83102_REG_ICID                0x900000d0u

#define HX83102_FW_STOP_CMD             0x000000a5u
#define HX83102_FW_STOP_ACK             0x87u
#define HX83102_STATE_ACTIVE            0x05u
#define HX83102_STATE_SAFE_MODE         0x0cu

#define HX83102_ICID_HX83102A           0x83102au
#define HX83102_ICID_HX83102B           0x83102bu
#define HX83102_ICID_HX83102D           0x83102du
#define HX83102_ICID_HX83102E           0x83102eu

#define HX83102_COORD_INFO_LEN          56u
#define HX83102_SEC_EXTRA_LEN           24u
#define HX83102_EVENT_LEN               (HX83102_COORD_INFO_LEN + HX83102_SEC_EXTRA_LEN)

struct hx83102_point {
	bool            active;
	uint16_t        x, y;           /* raw panel coordinates (0..max_x, 0..max_y) */
	uint8_t         width, major, minor;
};

struct hx83102_frame {
	uint32_t                active_mask;
	bool                    has_sec_extra;
	struct hx83102_point    points[HX83102_MAX_POINTS];
};

static inline uint32_t
hx83102_decode_icid(const uint8_t id_buf[4])
{
	return ((uint32_t)id_buf[3] << 16) | ((uint32_t)id_buf[2] << 8) | id_buf[1];
}

static inline bool
hx83102_icid_known(uint32_t ic_id)
{
	return ic_id == HX83102_ICID_HX83102E || ic_id == HX83102_ICID_HX83102D ||
	       ic_id == HX83102_ICID_HX83102B || ic_id == HX83102_ICID_HX83102A;
}

static inline bool
hx83102_is_esd_or_empty(const uint8_t *buf, uint32_t len)
{
	uint8_t first = buf[0];

	if (first != 0x00u && first != 0xebu && first != 0xecu && first != 0xedu) {
		return false;
	}
	for (uint32_t i = 1; i < len; i++) {
		if (buf[i] != first) {
			return false;
		}
	}
	return true;
}

static inline bool
hx83102_verify_checksum(const uint8_t buf[HX83102_EVENT_LEN], bool *has_sec_extra)
{
	uint32_t sum56 = 0, sum80 = 0;
	uint32_t i;

	for (i = 0; i < HX83102_COORD_INFO_LEN; i++) {
		sum56 += buf[i];
	}
	sum80 = sum56;
	for (; i < HX83102_EVENT_LEN; i++) {
		sum80 += buf[i];
	}
	if ((sum80 & 0xffu) == 0) {
		if (has_sec_extra != NULL) {
			*has_sec_extra = true;
		}
		return true;
	}
	if ((sum56 & 0xffu) == 0) {
		if (has_sec_extra != NULL) {
			*has_sec_extra = false;
		}
		return true;
	}
	return false;
}

/* Parse an 80-byte HX83102E event stack packet. Returns false on ESD/empty or bad checksum. */
static inline bool
hx83102_parse_event(const uint8_t buf[HX83102_EVENT_LEN], uint16_t max_x, uint16_t max_y,
    struct hx83102_frame *out)
{
	uint32_t remaining;

	for (uint32_t i = 0; i < HX83102_MAX_POINTS; i++) {
		out->points[i].active = false;
	}
	out->active_mask = 0;
	out->has_sec_extra = false;

	if (hx83102_is_esd_or_empty(buf, HX83102_COORD_INFO_LEN)) {
		return false;
	}
	if (!hx83102_verify_checksum(buf, &out->has_sec_extra)) {
		return false;
	}
	remaining = (buf[HX83102_COORD_INFO_LEN - 4] == 0xffu) ? 0u : (uint32_t)(buf[HX83102_COORD_INFO_LEN - 4] & 0x0fu);
	for (uint32_t i = 0; i < HX83102_MAX_POINTS && remaining > 0; i++) {
		uint16_t x = (uint16_t)((uint16_t)buf[i * 4] << 8 | buf[i * 4 + 1]);
		uint16_t y = (uint16_t)((uint16_t)buf[i * 4 + 2] << 8 | buf[i * 4 + 3]);
		uint8_t w = buf[HX83102_MAX_POINTS * 4 + i];
		uint8_t maj = w, min = w;

		if (x == HX83102_INVALID_COORD || y == HX83102_INVALID_COORD) {
			continue;
		}
		if (x > max_x || y > max_y) {
			continue;
		}
		if (out->has_sec_extra) {
			uint8_t smaj = buf[HX83102_COORD_INFO_LEN + i * 2];
			uint8_t smin = buf[HX83102_COORD_INFO_LEN + i * 2 + 1];

			if (smaj) {
				maj = smaj;
			}
			if (smin) {
				min = smin;
			}
		}
		out->points[i].active = true;
		out->points[i].x = x;
		out->points[i].y = y;
		out->points[i].width = w;
		out->points[i].major = maj;
		out->points[i].minor = min;
		out->active_mask |= (1u << i);
		remaining--;
	}
	return true;
}

static inline uint32_t
hx83102_scale_coord(uint16_t raw, uint16_t max_val)
{
	if (max_val == 0) {
		return 0;
	}
	if (raw >= max_val) {
		return 65535u;
	}
	return (uint32_t)(((uint64_t)raw * 65535ULL) / max_val);
}

#endif /* HAKIOS_HX83102E_PROTOCOL_H */
