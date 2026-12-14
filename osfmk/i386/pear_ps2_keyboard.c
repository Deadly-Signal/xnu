/* SPDX-License-Identifier: APSL-2.0
 * Copyright (c) 2026 pearOS XNU Edition contributors.
 *
 * PC console keyboard transport. IRQ1 drains the i8042 into a bounded SPSC
 * ring; the console thread decodes and feeds the BSD tty. If firmware lacks
 * a usable ISA route, retain the bounded polled transport.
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
static uint32_t irq_vector;
static bool irq_mode;
static uint8_t ring[256];
static unsigned int head, tail, dropped;
static unsigned int reported_irq;

/* One producer (IRQ) and one consumer (console thread). Store the byte
 * before publishing head; the consumer releases tail after reading it. */
static bool
ps2_interrupt(void *context)
{
	(void)context;
	bool claimed = false;
	for (unsigned int i = 0; i < 64; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff || !(status & PS2_OBF)) break;
		uint8_t byte = inb(PS2_DATA);
		claimed = true;
		if (status & PS2_AUX) continue;
		unsigned int write = __atomic_load_n(&head, __ATOMIC_RELAXED);
		unsigned int read = __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
		if ((status & PS2_ERROR) || write - read >= sizeof(ring)) {
			__atomic_store_n(&dropped, 1, __ATOMIC_RELEASE);
			continue;
		}
		ring[write % sizeof(ring)] = byte;
		__atomic_store_n(&head, write + 1, __ATOMIC_RELEASE);
	}
	return claimed;
}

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
	/* The platform expert is initialized before BSD starts the console
	 * input thread. Install the route while the device IRQ is masked. */
	unsigned int force_poll = 0;
	PE_parse_boot_argn("pear_ps2_poll", &force_poll, sizeof(force_poll));
	if (!force_poll && pear_register_isa_irq(1, ps2_interrupt, &keymap, &irq_vector)) {
		/* 0xae enabled the keyboard clock after the first config read.
		 * Do not restore that stale disable bit when enabling IRQ1. */
		config = (config | PS2_IRQ1) & ~0x10;
		if (ps2_write(PS2_COMMAND, 0x60) && ps2_write(PS2_DATA, config)) {
			irq_mode = true;
			printf("pearOS: PS/2 IRQ1 routed vector=0x%x\n", irq_vector);
		} else {
			pear_release_isa_irq(&keymap, irq_vector);
		}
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
	if (irq_mode && __atomic_exchange_n(&dropped, 0, __ATOMIC_ACQ_REL)) {
		// A lost make/break byte invalidates modifier state and prefixes.
		keymap = (struct pear_ps2_keymap){0};
		__atomic_store_n(&tail, __atomic_load_n(&head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
	}
	for (unsigned int i = 0; i < 64; ++i) {
		uint8_t byte;
		if (irq_mode) {
			unsigned int read = __atomic_load_n(&tail, __ATOMIC_RELAXED);
			if (read == __atomic_load_n(&head, __ATOMIC_ACQUIRE)) break;
			byte = ring[read % sizeof(ring)];
			__atomic_store_n(&tail, read + 1, __ATOMIC_RELEASE);
			if (!reported_irq) {
				reported_irq = 1;
				printf("pearOS: PS/2 IRQ1 input delivered\n");
			}
		} else {
			uint8_t status = inb(PS2_STATUS);
			if (status == 0xff || !(status & PS2_OBF)) break;
			byte = inb(PS2_DATA);
			if (status & PS2_AUX) continue;
			if (status & PS2_ERROR) {
				keymap = (struct pear_ps2_keymap){0};
				continue;
			}
		}
		uint8_t chars[PEAR_PS2_MAX_BYTES];
		unsigned int count = pear_ps2_decode(&keymap, byte, chars);
		for (unsigned int j = 0; j < count; ++j) {
			cons_cinput((char)chars[j]);
		}
	}
}
