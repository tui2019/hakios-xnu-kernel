/*
 * /dev/hakios-touch: touch samples on their way from whoever produces them to the
 * program that turns them into HID events for the window server.
 *
 * Darwin expects touches from Apple's multitouch driver through IOHIDFamily; neither exists
 * here. Instead a producer -- a kernel driver for a real touch controller or for an emulated
 * pointer, or a user program replaying a script -- posts samples, and code of ours running
 * inside backboardd reads them and synthesizes the events. Both sides use the same record.
 *
 *   write(): one or more records (time is ignored; the kernel stamps them)
 *   read():  blocks until there is at least one record, returns as many whole ones as fit
 */
#ifndef _SYS_HAKIOS_INPUT_H_
#define _SYS_HAKIOS_INPUT_H_

#include <stdint.h>

#define HAKIOS_TOUCH_DEVICE    "/dev/hakios-touch"

#define HAKIOS_TOUCH_DOWN      1       /* a finger has landed */
#define HAKIOS_TOUCH_MOVE      2
#define HAKIOS_TOUCH_UP        3       /* it has lifted (x, y: where it was last) */
#define HAKIOS_BUTTON_DOWN     4       /* a hardware button; `finger` says which (HAKIOS_BUTTON_*), x and y are 0 */
#define HAKIOS_BUTTON_UP       5
#define HAKIOS_STYLUS_HOVER    6       /* EMR stylus in range (not touching); `finger` packs pressure/tilt/buttons/hover */
#define HAKIOS_STYLUS_DOWN     7       /* EMR stylus tip landed */
#define HAKIOS_STYLUS_MOVE     8       /* EMR stylus tip moving */
#define HAKIOS_STYLUS_UP       9       /* EMR stylus tip lifted / left range */

#define HAKIOS_BUTTON_LOCK     1       /* the side button */
#define HAKIOS_BUTTON_VOLUME_UP 2
#define HAKIOS_BUTTON_VOLUME_DOWN 3
#define HAKIOS_BUTTON_HOME     4

static inline uint32_t
hakios_stylus_pack(uint16_t pressure, int8_t tilt_x, int8_t tilt_y, int side_button, int eraser, uint8_t height)
{
	return ((uint32_t)(pressure & 0x0fffu)) |
	       ((uint32_t)(uint8_t)tilt_x << 12) |
	       ((uint32_t)(uint8_t)tilt_y << 20) |
	       (side_button ? (1u << 28) : 0u) |
	       (eraser ? (1u << 29) : 0u) |
	       ((uint32_t)(height >> 6) << 30);
}

static inline uint16_t hakios_stylus_pressure(uint32_t meta) { return (uint16_t)(meta & 0x0fffu); }
static inline int8_t hakios_stylus_tilt_x(uint32_t meta) { return (int8_t)((meta >> 12) & 0xffu); }
static inline int8_t hakios_stylus_tilt_y(uint32_t meta) { return (int8_t)((meta >> 20) & 0xffu); }
static inline int hakios_stylus_side_button(uint32_t meta) { return (meta >> 28) & 1u; }
static inline int hakios_stylus_eraser(uint32_t meta) { return (meta >> 29) & 1u; }
static inline uint8_t hakios_stylus_hover_tier(uint32_t meta) { return (uint8_t)((meta >> 30) & 3u); }

struct hakios_touch {
	uint64_t time;                  /* mach_absolute_time() when the sample was posted */
	uint32_t type;                  /* HAKIOS_TOUCH_* or HAKIOS_BUTTON_DOWN/UP */
	uint32_t finger;                /* which finger, from 0 (or which button) */
	uint32_t x, y;                  /* position on the display, 0 = left/top edge, 65535 = right/bottom edge */
};
/* (posted by the kernel, read by the Darwin side, built apart: its size changes in both or not at all) */
_Static_assert(sizeof(struct hakios_touch) == 24, "a touch sample is 24 bytes");

/*
 * /dev/hakios-hid: the HID devices programs make through IOHIDUserDevice (bluetoothd, for a Bluetooth keyboard, mouse or
 * game controller), from the stand-in for IOHIDResource (iokit/Kernel/MiniIOHIDResource.cpp) to backboardd
 * (bsd/dev/hakios_hid.c). read(): whole records, each a struct hakios_hid_record and its LENGTH bytes, padded to 8.
 */
#define HAKIOS_HID_DEVICE      "/dev/hakios-hid"
#define HAKIOS_HID_ADD         1       /* a device made: its properties as the program gave them (IOCFSerialize's XML) */
#define HAKIOS_HID_REPORT      2       /* an input report of it */
#define HAKIOS_HID_REMOVE      3       /* it is gone */

struct hakios_hid_record {
	uint32_t type;                  /* HAKIOS_HID_* */
	uint32_t device;                /* which: a number from 1, the same from ADD to REMOVE */
	uint32_t length;                /* the bytes after this */
	uint32_t reserved;
	uint64_t time;                  /* mach_absolute_time() of the report (the program's), or when it was made */
};

#ifdef KERNEL
/* For drivers; not from interrupt context. */
void hakios_touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y);
void hakios_input_init(void);
void hakios_virtio_input_init(void);   /* boot-arg virtio_input=1: QEMU's virtio pointer and keyboard */
void hakios_goodix_init(void);         /* boot-arg touchscreen=1: the phone's touch screen */
void hakios_cpufreq_init(void);        /* boot-arg cpufreq=1: the phone's processor at full speed */
#endif

#endif /* _SYS_HAKIOS_INPUT_H_ */
