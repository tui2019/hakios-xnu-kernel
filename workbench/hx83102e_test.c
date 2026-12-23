/*
 * Host unit tests for Himax HX83102E SPI event-stack parser (drivers/board/hx83102e_protocol.h).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board/hx83102e_protocol.h"

static int failures;

#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		failures++; \
	} \
} while (0)

static void
fix_checksum(uint8_t buf[HX83102_EVENT_LEN], uint32_t len)
{
	uint32_t sum = 0;

	buf[len - 1] = 0;
	for (uint32_t i = 0; i < len - 1; i++) {
		sum += buf[i];
	}
	buf[len - 1] = (uint8_t)((256u - (sum & 0xffu)) & 0xffu);
}

static void
samsung_80b_multitouch(void)
{
	uint8_t buf[HX83102_EVENT_LEN];
	struct hx83102_frame f;

	memset(buf, 0, sizeof(buf));
	/* Mark unused slots 0xffff */
	for (int i = 0; i < HX83102_MAX_POINTS; i++) {
		buf[i * 4] = 0xff;
		buf[i * 4 + 1] = 0xff;
		buf[i * 4 + 2] = 0xff;
		buf[i * 4 + 3] = 0xff;
	}
	/* Slot 0: (600, 1000) center of 1200x2000; Slot 2: (1200, 2000) bottom-right */
	buf[0] = 600 >> 8;  buf[1] = 600 & 0xff;
	buf[2] = 1000 >> 8; buf[3] = 1000 & 0xff;
	buf[8] = 1200 >> 8; buf[9] = 1200 & 0xff;
	buf[10] = 2000 >> 8; buf[11] = 2000 & 0xff;
	buf[40] = 12; buf[42] = 15;
	buf[52] = 2; /* 2 fingers */
	/* Samsung extra major/minor for slot 0 */
	buf[56] = 22; buf[57] = 18;
	/* Break 56-byte checksum slightly so only 80-byte sum passes */
	buf[55] = 0x55;
	fix_checksum(buf, HX83102_EVENT_LEN);

	CHECK(hx83102_parse_event(buf, 1200, 2000, &f), "valid 80-byte Samsung event");
	CHECK(f.has_sec_extra, "detected Samsung 80-byte checksum");
	CHECK(f.active_mask == ((1u << 0) | (1u << 2)), "mask %#x", f.active_mask);
	CHECK(f.points[0].x == 600 && f.points[0].y == 1000 && f.points[0].major == 22 && f.points[0].minor == 18, "slot 0");
	CHECK(f.points[2].x == 1200 && f.points[2].y == 2000, "slot 2");
	CHECK(hx83102_scale_coord(600, 1200) == 32767, "center x scale %u", hx83102_scale_coord(600, 1200));
	CHECK(hx83102_scale_coord(2000, 2000) == 65535, "max y scale");
}

static void
release_esd_and_icid(void)
{
	uint8_t buf[HX83102_EVENT_LEN];
	struct hx83102_frame f;
	const uint8_t id_e[4] = { 0x00, 0x2e, 0x10, 0x83 };

	/* All-zeros & 0xeb ESD frames rejected */
	memset(buf, 0x00, sizeof(buf));
	CHECK(!hx83102_parse_event(buf, 1200, 2000, &f), "all-zero rejected");
	memset(buf, 0xeb, sizeof(buf));
	CHECK(!hx83102_parse_event(buf, 1200, 2000, &f), "0xeb ESD rejected");

	/* All-released (finger_num == 0xff) with valid 56-byte checksum */
	memset(buf, 0xff, HX83102_COORD_INFO_LEN);
	memset(buf + HX83102_COORD_INFO_LEN, 0x11, HX83102_SEC_EXTRA_LEN);
	fix_checksum(buf, HX83102_COORD_INFO_LEN);
	CHECK(hx83102_parse_event(buf, 1200, 2000, &f), "all-released accepted");
	CHECK(f.active_mask == 0, "zero fingers active");

	/* Corrupted checksum rejected */
	buf[55] ^= 0x01;
	CHECK(!hx83102_parse_event(buf, 1200, 2000, &f), "bad checksum rejected");

	/* ICID decode */
	CHECK(hx83102_decode_icid(id_e) == HX83102_ICID_HX83102E && hx83102_icid_known(hx83102_decode_icid(id_e)), "HX83102E ICID");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "samsung_80b_multitouch", samsung_80b_multitouch },
		{ "release_esd_and_icid", release_esd_and_icid },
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
