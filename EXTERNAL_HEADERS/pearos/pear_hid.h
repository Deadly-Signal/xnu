/* SPDX-License-Identifier: APSL-2.0 */
#ifndef _PEAROS_PEAR_HID_H_
#define _PEAROS_PEAR_HID_H_

#include <stdint.h>

/*
 * PearOS normalized HID event contract. Keyboard codes use USB HID usage page
 * 0x07, button codes use page 0x09, and relative/absolute axis codes use the
 * Linux EV_REL/EV_ABS values carried by VirtIO input devices.
 */
enum {
	kPearHIDKey = 1,
	kPearHIDRelative = 2,
	kPearHIDAbsolute = 3,
	kPearHIDButton = 4,

	kPearHIDKeyboardPage = 0x07,
	kPearHIDButtonPage = 0x09,

	kPearHIDSourcePS2Keyboard = 1,
	kPearHIDSourcePS2Mouse = 2,
	kPearHIDSourceVirtIOKeyboard = 3,
	kPearHIDSourceVirtIOPointer = 4,

	kPearHIDEventCapacity = 256,
	kPearHIDBatchCapacity = 32,
};

typedef struct PearHIDEvent {
	uint64_t sequence;
	uint64_t timestamp;
	uint16_t type;
	uint16_t usagePage;
	uint16_t code;
	uint16_t source;
	int32_t value;
	uint32_t reserved;
} PearHIDEvent;

typedef struct PearHIDEventBatch {
	uint64_t nextSequence;
	uint32_t count;
	uint32_t flags;
	PearHIDEvent events[kPearHIDBatchCapacity];
} PearHIDEventBatch;

#if defined(__cplusplus)
static_assert(sizeof(PearHIDEvent) == 32,
    "PearHIDEvent is part of the userspace ABI");
static_assert(sizeof(PearHIDEventBatch) == 1040,
    "PearHIDEventBatch is part of the userspace ABI");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(PearHIDEvent) == 32,
    "PearHIDEvent is part of the userspace ABI");
_Static_assert(sizeof(PearHIDEventBatch) == 1040,
    "PearHIDEventBatch is part of the userspace ABI");
#endif

enum {
	kPearHIDBatchOverflow = 1U,
};

enum {
	/* Ordinary observers do not divert keyboard input from the console. */
	kPearHIDDesktopConnection = 1,
	kPearHIDReadEventsSelector = 0,
};

/* The platform expert exports these to in-kernel input providers. */
#ifdef __cplusplus
extern "C" {
#endif
/* Returns whether the desktop owned the keyboard at publication time. */
int pear_hid_publish_event(const PearHIDEvent *event);
int pear_hid_keyboard_claimed(void);
#ifdef __cplusplus
}
#endif

#endif /* _PEAROS_PEAR_HID_H_ */
