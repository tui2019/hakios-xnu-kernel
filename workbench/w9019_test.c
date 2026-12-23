/*
 * Host unit tests for Wacom W9019 S Pen protocol & Apple Pencil stylus metadata packing.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board/input.h"
#include "board/w9019_protocol.h"

static int failures;

#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		failures++; \
	} \
} while (0)

static void
query_and_coord_transform(void)
{
	uint8_t qbuf[W9019_QUERY_BUFFER];
	struct w9019_query_info info;
	struct w9019_transform tf;
	uint8_t pkt[W9019_COORD_PACKET_LEN];
	struct w9019_sample s;

	memset(qbuf, 0, sizeof(qbuf));
	qbuf[W9019_QUERY_POS + 0] = W9019_QUERY_HEADER_MAGIC;
	qbuf[W9019_QUERY_POS + 1] = 22400 >> 8; qbuf[W9019_QUERY_POS + 2] = 22400 & 0xff;
	qbuf[W9019_QUERY_POS + 3] = 13440 >> 8; qbuf[W9019_QUERY_POS + 4] = 13440 & 0xff;
	qbuf[W9019_QUERY_POS + 5] = 4095 >> 8;  qbuf[W9019_QUERY_POS + 6] = 4095 & 0xff;
	qbuf[W9019_QUERY_POS + 7] = 0x01;       qbuf[W9019_QUERY_POS + 8] = 0x23;
	qbuf[W9019_QUERY_POS + 9] = W9019_MPU_W9019;
	qbuf[W9019_QUERY_POS + 11] = 63;
	qbuf[W9019_QUERY_POS + 12] = 63;
	qbuf[W9019_QUERY_POS + 13] = 255;

	CHECK(w9019_parse_query(qbuf, &info), "query parsed");
	CHECK(info.max_x == 22400 && info.max_y == 13440 && info.max_pressure == 4095 && info.mpu_ver == W9019_MPU_W9019,
	    "query fields");

	/* SM-P613 transform: origin=(0,0), x_invert=0, y_invert=1, xy_switch=1 */
	tf.origin_x = 0; tf.origin_y = 0;
	tf.max_x = info.max_x; tf.max_y = info.max_y;
	tf.x_invert = false; tf.y_invert = true; tf.xy_switch = true;

	memset(pkt, 0, sizeof(pkt));
	/* rdy=1 (0x80), tip=1 (0x10), side_btn=1 (0x20) -> 0xB0 */
	pkt[0] = 0xB0;
	pkt[1] = 11200 >> 8; pkt[2] = 11200 & 0xff; /* raw x = half */
	pkt[3] = 3360 >> 8;  pkt[4] = 3360 & 0xff;  /* raw y = quarter -> inverted = 10080 -> swapped to display x */
	pkt[5] = 0x0A;       pkt[6] = 0xBC;         /* pressure = 0xABC = 2748 */
	pkt[7] = 128;                               /* height = 128 */
	pkt[8] = (uint8_t)(int8_t)(-25);            /* raw tilt_x = -25 -> swapped to tilt_y = -25 */
	pkt[9] = (uint8_t)(int8_t)(30);             /* raw tilt_y = +30 -> inverted -30 -> swapped to tilt_x = -30 */

	CHECK(w9019_parse_coord(pkt, &tf, &s), "coord parsed");
	CHECK(s.in_range && s.tip_down && s.side_button && !s.eraser, "flags");
	CHECK(s.x == 10080 && s.y == 11200, "transformed x=%d y=%d", s.x, s.y);
	CHECK(s.pressure == 0xABC && s.height == 128, "pressure/height");
	CHECK(s.tilt_x == -30 && s.tilt_y == -25, "transformed tilt %d/%d", s.tilt_x, s.tilt_y);

	/* Round-trip 32-bit hakios_stylus_pack / unpack (ABI stays 24-byte struct hakios_touch) */
	uint32_t meta = hakios_stylus_pack(s.pressure, s.tilt_x, s.tilt_y, s.side_button, s.eraser, s.height);
	CHECK(hakios_stylus_pressure(meta) == 0xABC, "packed pressure");
	CHECK(hakios_stylus_tilt_x(meta) == -30 && hakios_stylus_tilt_y(meta) == -25, "packed tilt");
	CHECK(hakios_stylus_side_button(meta) == 1 && hakios_stylus_eraser(meta) == 0, "packed buttons");
	CHECK(hakios_stylus_hover_tier(meta) == 2, "packed hover tier %u", hakios_stylus_hover_tier(meta));
}

static void
hover_and_leave(void)
{
	struct w9019_transform tf = { 0, 0, 22400, 13440, false, true, true };
	uint8_t pkt[W9019_COORD_PACKET_LEN];
	struct w9019_sample s;

	memset(pkt, 0, sizeof(pkt));
	pkt[0] = 0x80; /* rdy=1, tip=0 (hovering!) */
	pkt[7] = 200;
	CHECK(w9019_parse_coord(pkt, &tf, &s), "hover parsed");
	CHECK(s.in_range && !s.tip_down && s.height == 200, "hover state");

	/* Also verify W9021 (WEZ01 @ 0x56) 32-byte query buffer with COM_QUERY_POS=16 */
	uint8_t q9021[W9021_QUERY_BUFFER];
	struct w9019_query_info info21;
	memset(q9021, 0, sizeof(q9021));
	q9021[W9021_QUERY_POS + 0] = W9019_QUERY_HEADER_MAGIC;
	q9021[W9021_QUERY_POS + 1] = 22400 >> 8; q9021[W9021_QUERY_POS + 2] = 22400 & 0xff;
	q9021[W9021_QUERY_POS + 3] = 13440 >> 8; q9021[W9021_QUERY_POS + 4] = 13440 & 0xff;
	q9021[W9021_QUERY_POS + 5] = 4095 >> 8;  q9021[W9021_QUERY_POS + 6] = 4095 & 0xff;
	q9021[W9021_QUERY_POS + 9] = W9019_MPU_W9021;
	CHECK(wacom_parse_query_at(q9021, sizeof(q9021), W9021_QUERY_POS, &info21), "w9021 query parsed");
	CHECK(info21.mpu_ver == W9019_MPU_W9021 && info21.max_x == 22400 && info21.max_y == 13440, "w9021 fields");

	/* Pen leaves range (rdy=0) */
	pkt[0] = 0x00;
	CHECK(w9019_parse_coord(pkt, &tf, &s), "leave parsed");
	CHECK(!s.in_range && !s.tip_down && s.pressure == 0, "leave clears state");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "query_and_coord_transform", query_and_coord_transform },
		{ "hover_and_leave", hover_and_leave },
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
