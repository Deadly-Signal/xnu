/* SPDX-License-Identifier: APSL-2.0
 * Copyright (c) 2026 pearOS XNU Edition contributors.
 *
 * PC console keyboard transport. The generic platform does not yet route
 * legacy ISA interrupts, so the console input thread owns the i8042 and
 * drains it alongside the UART. No interrupt handler calls the tty.
 */
#include <mach/vm_types.h>
#include <i386/pear_ps2_keyboard.h>
#include <i386/pear_ps2_keymap.h>
#include <i386/pio.h>
#include <i386/acpi.h>
#include <kern/clock.h>
#include <kern/misc_protos.h>
#include <pexpert/pexpert.h>

extern void cons_cinput(char ch);

enum {
	PS2_DATA = 0x60,
	PS2_STATUS = 0x64,
	PS2_COMMAND = 0x64,
	PS2_OBF = 0x01,
	PS2_IBF = 0x02,
	PS2_AUX = 0x20,
	PS2_ERROR = 0xc0,
	PS2_IRQ1 = 0x01,
	PS2_IRQ12 = 0x02,
	PS2_TRANSLATE = 0x40,
};

static struct pear_ps2_keymap keymap;

/* Bound each wait to approximately 50ms; absent hardware cannot hang boot. */
static bool
ps2_write(uint16_t port, uint8_t value)
{
	for (unsigned int i = 0; i < 5000; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff) {
			return false;
		}
		if (!(status & PS2_IBF)) {
			outb(port, value);
			return true;
		}
		delay(10);
	}
	return false;
}

static bool
ps2_read(uint8_t *value)
{
	for (unsigned int i = 0; i < 5000; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff) {
			return false;
		}
		if (status & PS2_OBF) {
			uint8_t byte = inb(PS2_DATA);
			if (!(status & (PS2_AUX | PS2_ERROR))) {
				*value = byte;
				return true;
			}
		}
		delay(10);
	}
	return false;
}

static bool
ps2_device_command(uint8_t command)
{
	for (unsigned int attempt = 0; attempt < 3; ++attempt) {
		if (!ps2_write(PS2_DATA, command)) {
			return false;
		}
		for (unsigned int i = 0; i < 8; ++i) {
			uint8_t reply;
			if (!ps2_read(&reply)) {
				return false;
			}
			if (reply == 0xfa) {
				return true;
			}
			if (reply == 0xfe) {
				break;
			}
		}
	}
	return false;
}

bool
pear_ps2_keyboard_init(void)
{
	unsigned int enabled = 0;
	PE_parse_boot_argn("pear_ps2_keyboard", &enabled, sizeof(enabled));
	if (!enabled || !acpi_has_8042()) {
		return false;
	}

	/* Disable both ports while claiming the controller. The auxiliary
	 * port stays disabled until a mouse driver shares this controller. */
	uint8_t config;
	if (!ps2_write(PS2_COMMAND, 0xad) || !ps2_write(PS2_COMMAND, 0xa7)) {
		goto fail;
	}
	for (unsigned int i = 0; i < 64 && (inb(PS2_STATUS) & PS2_OBF); ++i) {
		(void)inb(PS2_DATA);
	}
	if (!ps2_write(PS2_COMMAND, 0x20) || !ps2_read(&config)) {
		goto fail;
	}
	/* Disable IRQs (polling); translate keyboard set 2 to set 1. */
	config = (config | PS2_TRANSLATE) & ~(PS2_IRQ1 | PS2_IRQ12);
	if (!ps2_write(PS2_COMMAND, 0x60) || !ps2_write(PS2_DATA, config) ||
	    !ps2_write(PS2_COMMAND, 0xae) ||
	    !ps2_device_command(0xf5) ||
	    !ps2_device_command(0xf0) || !ps2_device_command(0x02) ||
	    !ps2_device_command(0xf4)) {
		goto fail;
	}
	printf("pearOS: PS/2 console keyboard ready\n");
	return true;

fail:
	printf("pearOS: PS/2 console keyboard unavailable; using serial\n");
	return false;
}

void
pear_ps2_keyboard_poll(void)
{
	/* Bound each drain for scheduling fairness; never inject mouse data. */
	for (unsigned int i = 0; i < 64; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff || !(status & PS2_OBF)) {
			break;
		}
		uint8_t byte = inb(PS2_DATA);
		if (status & PS2_AUX) {
			continue;
		}
		if (status & PS2_ERROR) {
			keymap = (struct pear_ps2_keymap){0};
			continue;
		}
		uint8_t chars[PEAR_PS2_MAX_BYTES];
		unsigned int count = pear_ps2_decode(&keymap, byte, chars);
		for (unsigned int j = 0; j < count; ++j) {
			cons_cinput((char)chars[j]);
		}
	}
}
