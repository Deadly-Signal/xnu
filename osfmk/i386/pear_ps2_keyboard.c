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
#include <pearos/pear_hid.h>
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
static struct pear_ps2_keymap virtio_keymap;
static uint32_t irq_vector;
static bool irq_mode;
static bool ps2_controller_active;
static unsigned int controller_irq_lock;
static uint8_t ps2_controller_config;
static uint8_t ring[256];
static unsigned int head, tail, dropped;
static uint8_t hid_key_ring[256];
/* The consumer can run after WindowServer exits. Keep the original route. */
static bool hid_key_claimed[sizeof(hid_key_ring)];
static unsigned int hid_key_head, hid_key_tail, hid_key_dropped;
static unsigned int reported_irq;
static uint8_t mouse_ring[256];
static unsigned int mouse_head, mouse_tail, mouse_dropped;
static uint32_t mouse_irq_vector;
static bool mouse_irq_mode;
static uint8_t mouse_packet[4];
static unsigned int mouse_packet_length;
static unsigned int mouse_packet_size = 3;
static uint8_t mouse_buttons;

/*
 * Feed standardized keyboard usages into the same console decoder as the
 * physical set-1 keyboard. This preserves tty editing semantics without
 * making the VirtIO transport own terminal policy.
 */
static bool
hid_usage_to_set1(uint16_t usage, uint8_t *scan, bool *extended)
{
	*extended = false;
	switch (usage) {
	case 0x04: *scan = 0x1e; return true; /* A */
	case 0x05: *scan = 0x30; return true; /* B */
	case 0x06: *scan = 0x2e; return true; /* C */
	case 0x07: *scan = 0x20; return true; /* D */
	case 0x08: *scan = 0x12; return true; /* E */
	case 0x09: *scan = 0x21; return true; /* F */
	case 0x0a: *scan = 0x22; return true; /* G */
	case 0x0b: *scan = 0x23; return true; /* H */
	case 0x0c: *scan = 0x17; return true; /* I */
	case 0x0d: *scan = 0x24; return true; /* J */
	case 0x0e: *scan = 0x25; return true; /* K */
	case 0x0f: *scan = 0x26; return true; /* L */
	case 0x10: *scan = 0x32; return true; /* M */
	case 0x11: *scan = 0x31; return true; /* N */
	case 0x12: *scan = 0x18; return true; /* O */
	case 0x13: *scan = 0x19; return true; /* P */
	case 0x14: *scan = 0x10; return true; /* Q */
	case 0x15: *scan = 0x13; return true; /* R */
	case 0x16: *scan = 0x1f; return true; /* S */
	case 0x17: *scan = 0x14; return true; /* T */
	case 0x18: *scan = 0x16; return true; /* U */
	case 0x19: *scan = 0x2f; return true; /* V */
	case 0x1a: *scan = 0x11; return true; /* W */
	case 0x1b: *scan = 0x2d; return true; /* X */
	case 0x1c: *scan = 0x15; return true; /* Y */
	case 0x1d: *scan = 0x2c; return true; /* Z */
	case 0x1e: *scan = 0x02; return true; /* 1 */
	case 0x1f: *scan = 0x03; return true;
	case 0x20: *scan = 0x04; return true;
	case 0x21: *scan = 0x05; return true;
	case 0x22: *scan = 0x06; return true;
	case 0x23: *scan = 0x07; return true;
	case 0x24: *scan = 0x08; return true;
	case 0x25: *scan = 0x09; return true;
	case 0x26: *scan = 0x0a; return true;
	case 0x27: *scan = 0x0b; return true; /* 0 */
	case 0x28: *scan = 0x1c; return true; /* Enter */
	case 0x29: *scan = 0x01; return true; /* Escape */
	case 0x2a: *scan = 0x0e; return true; /* Backspace */
	case 0x2b: *scan = 0x0f; return true; /* Tab */
	case 0x2c: *scan = 0x39; return true; /* Space */
	case 0x2d: *scan = 0x0c; return true; /* - */
	case 0x2e: *scan = 0x0d; return true; /* = */
	case 0x2f: *scan = 0x1a; return true; /* [ */
	case 0x30: *scan = 0x1b; return true; /* ] */
	case 0x31: *scan = 0x2b; return true; /* backslash */
	case 0x33: *scan = 0x27; return true; /* ; */
	case 0x34: *scan = 0x28; return true; /* apostrophe */
	case 0x35: *scan = 0x29; return true; /* grave */
	case 0x36: *scan = 0x33; return true; /* , */
	case 0x37: *scan = 0x34; return true; /* . */
	case 0x38: *scan = 0x35; return true; /* / */
	case 0x39: *scan = 0x3a; return true; /* Caps Lock */
	case 0x3a ... 0x43: *scan = 0x3b + usage - 0x3a; return true; /* F1-F10 */
	case 0x44: *scan = 0x57; return true; /* F11 */
	case 0x45: *scan = 0x58; return true; /* F12 */
	case 0x49: *scan = 0x52; *extended = true; return true; /* Insert */
	case 0x4a: *scan = 0x47; *extended = true; return true; /* Home */
	case 0x4b: *scan = 0x49; *extended = true; return true; /* Page Up */
	case 0x4c: *scan = 0x53; *extended = true; return true; /* Delete */
	case 0x4d: *scan = 0x4f; *extended = true; return true; /* End */
	case 0x4e: *scan = 0x51; *extended = true; return true; /* Page Down */
	case 0x4f: *scan = 0x4d; *extended = true; return true; /* Right */
	case 0x50: *scan = 0x4b; *extended = true; return true; /* Left */
	case 0x51: *scan = 0x50; *extended = true; return true; /* Down */
	case 0x52: *scan = 0x48; *extended = true; return true; /* Up */
	case 0x53: *scan = 0x45; return true; /* Keypad Num Lock */
	case 0x54: *scan = 0x35; *extended = true; return true; /* Keypad / */
	case 0x55: *scan = 0x37; return true; /* Keypad * */
	case 0x56: *scan = 0x4a; return true; /* Keypad - */
	case 0x57: *scan = 0x4e; return true; /* Keypad + */
	case 0x58: *scan = 0x1c; *extended = true; return true; /* Keypad Enter */
	case 0x59: *scan = 0x4f; return true; /* Keypad 1 */
	case 0x5a: *scan = 0x50; return true;
	case 0x5b: *scan = 0x51; return true;
	case 0x5c: *scan = 0x4b; return true;
	case 0x5d: *scan = 0x4c; return true;
	case 0x5e: *scan = 0x4d; return true;
	case 0x5f: *scan = 0x47; return true;
	case 0x60: *scan = 0x48; return true;
	case 0x61: *scan = 0x49; return true;
	case 0x62: *scan = 0x52; return true; /* Keypad 0 */
	case 0x63: *scan = 0x53; return true; /* Keypad decimal */
	case 0x65: *scan = 0x5d; *extended = true; return true; /* Menu */
	case 0x67: *scan = 0x59; return true; /* Keypad = */
	case 0xe3: *scan = 0x5b; *extended = true; return true; /* LMeta */
	case 0xe7: *scan = 0x5c; *extended = true; return true; /* RMeta */
	case 0xe0: *scan = 0x1d; *extended = true; return true; /* LCtrl */
	case 0xe1: *scan = 0x2a; return true; /* LShift */
	case 0xe2: *scan = 0x38; return true; /* LAlt */
	case 0xe4: *scan = 0x1d; *extended = true; return true; /* RCtrl */
	case 0xe5: *scan = 0x36; return true; /* RShift */
	case 0xe6: *scan = 0x38; *extended = true; return true; /* RAlt */
	default: return false;
	}
}

static uint16_t
set1_to_hid_usage(uint8_t scan, bool extended)
{
	if (extended) {
		switch (scan) {
		case 0x1c: return 0x58; /* keypad enter */
		case 0x1d: return 0xe4; /* right control */
		case 0x35: return 0x54; /* keypad divide */
		case 0x38: return 0xe6; /* right alt */
		case 0x47: return 0x4a; /* home */
		case 0x48: return 0x52; /* up */
		case 0x49: return 0x4b; /* page up */
		case 0x4b: return 0x50; /* left */
		case 0x4d: return 0x4f; /* right */
		case 0x4f: return 0x4d; /* end */
		case 0x50: return 0x51; /* down */
		case 0x51: return 0x4e; /* page down */
		case 0x52: return 0x49; /* insert */
		case 0x53: return 0x4c; /* delete */
		default: return 0;
		}
	}
	switch (scan) {
	case 0x01: return 0x29;
	case 0x02 ... 0x0a: return 0x1e + scan - 0x02;
	case 0x0b: return 0x27;
	case 0x0e: return 0x2a;
	case 0x0f: return 0x2b;
	case 0x10: return 0x14;
	case 0x11: return 0x1a;
	case 0x12: return 0x08;
	case 0x13: return 0x15;
	case 0x14: return 0x17;
	case 0x15: return 0x1c;
	case 0x16: return 0x18;
	case 0x17: return 0x0c;
	case 0x18: return 0x12;
	case 0x19: return 0x13;
	case 0x1a: return 0x2f;
	case 0x1b: return 0x30;
	case 0x1c: return 0x28;
	case 0x1e: return 0x04;
	case 0x1f: return 0x16;
	case 0x20: return 0x07;
	case 0x21: return 0x09;
	case 0x22: return 0x0a;
	case 0x23: return 0x0b;
	case 0x24: return 0x0d;
	case 0x25: return 0x0e;
	case 0x26: return 0x0f;
	case 0x27: return 0x33;
	case 0x28: return 0x34;
	case 0x29: return 0x35;
	case 0x2a: return 0xe1;
	case 0x2b: return 0x31;
	case 0x2c: return 0x1d;
	case 0x2d: return 0x1b;
	case 0x2e: return 0x06;
	case 0x2f: return 0x19;
	case 0x30: return 0x05;
	case 0x31: return 0x11;
	case 0x32: return 0x10;
	case 0x33: return 0x36;
	case 0x34: return 0x37;
	case 0x35: return 0x38;
	case 0x36: return 0xe5;
	case 0x37: return 0x55;
	case 0x38: return 0xe2;
	case 0x39: return 0x2c;
	case 0x3a: return 0x39;
	case 0x3b ... 0x44: return 0x3a + scan - 0x3b;
	case 0x45: return 0x53; /* keypad Num Lock */
	case 0x47: return 0x5f; /* keypad 7 */
	case 0x48: return 0x60; /* keypad 8 */
	case 0x49: return 0x61; /* keypad 9 */
	case 0x4a: return 0x56; /* keypad - */
	case 0x4b: return 0x5c; /* keypad 4 */
	case 0x4c: return 0x5d; /* keypad 5 */
	case 0x4d: return 0x5e; /* keypad 6 */
	case 0x4e: return 0x57; /* keypad + */
	case 0x4f: return 0x59; /* keypad 1 */
	case 0x50: return 0x5a; /* keypad 2 */
	case 0x51: return 0x5b; /* keypad 3 */
	case 0x52: return 0x62; /* keypad 0 */
	case 0x53: return 0x63; /* keypad decimal */
	case 0x57: return 0x44;
	case 0x58: return 0x45;
	case 0x5b: return 0xe3;
	case 0x5c: return 0xe7;
	default: return 0;
	}
}

static bool
ps2_keyboard_publish(uint8_t byte)
{
	const bool extended = keymap.extended;
	if (byte == 0xe0 || byte == 0xe1 || keymap.pause_remaining) {
		return pear_hid_keyboard_claimed();
	}
	const uint16_t usage = set1_to_hid_usage(byte & 0x7f, extended);
	if (!usage) {
		return pear_hid_keyboard_claimed();
	}
	PearHIDEvent event = {
		.type = kPearHIDKey,
		.usagePage = kPearHIDKeyboardPage,
		.code = usage,
		.source = kPearHIDSourcePS2Keyboard,
		.value = (byte & 0x80) ? 0 : 1,
	};
	return pear_hid_publish_event(&event);
}

void
pear_ps2_keyboard_hid_event(uint16_t usagePage, uint16_t usage, int32_t value, bool claimed)
{
	if (usagePage != kPearHIDKeyboardPage) {
		return;
	}
	uint8_t scan;
	bool extended;
	if (!hid_usage_to_set1(usage, &scan, &extended)) {
		return;
	}
	uint8_t bytes[PEAR_PS2_MAX_BYTES];
	unsigned int count = 0;
	if (extended) {
		bytes[count++] = 0xe0;
	}
	bytes[count++] = (uint8_t)(scan | (value == 0 ? 0x80 : 0));
	for (unsigned int i = 0; i < count; ++i) {
		unsigned int write =
		    __atomic_load_n(&hid_key_head, __ATOMIC_RELAXED);
		unsigned int read =
		    __atomic_load_n(&hid_key_tail, __ATOMIC_ACQUIRE);
		if (write - read >= sizeof(hid_key_ring)) {
			__atomic_store_n(&hid_key_dropped, 1, __ATOMIC_RELEASE);
			return;
		}
		hid_key_ring[write % sizeof(hid_key_ring)] = bytes[i];
		hid_key_claimed[write % sizeof(hid_key_ring)] = claimed;
		__atomic_store_n(&hid_key_head, write + 1, __ATOMIC_RELEASE);
	}
}

/* One producer (IRQ) and one consumer (console thread). Store the byte
 * before publishing head; the consumer releases tail after reading it. */
static bool
ps2_interrupt(void *context)
{
	(void)context;
	/*
	 * IRQ1 and IRQ12 share the controller output buffer. Serialize both
	 * filters so either may drain bytes without turning the byte rings into
	 * multi-producer queues on an SMP system.
	 */
	while (__atomic_exchange_n(&controller_irq_lock, 1, __ATOMIC_ACQUIRE)) {
		__asm__ volatile("pause");
	}
	bool claimed = false;
	for (unsigned int i = 0; i < 64; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff || !(status & PS2_OBF)) break;
		uint8_t byte = inb(PS2_DATA);
		claimed = true;
		if (status & PS2_AUX) {
			unsigned int write = __atomic_load_n(&mouse_head, __ATOMIC_RELAXED);
			unsigned int read = __atomic_load_n(&mouse_tail, __ATOMIC_ACQUIRE);
			if ((status & PS2_ERROR) ||
			    write - read >= sizeof(mouse_ring)) {
				__atomic_store_n(&mouse_dropped, 1, __ATOMIC_RELEASE);
				continue;
			}
			mouse_ring[write % sizeof(mouse_ring)] = byte;
			__atomic_store_n(&mouse_head, write + 1, __ATOMIC_RELEASE);
			continue;
		}
		unsigned int write = __atomic_load_n(&head, __ATOMIC_RELAXED);
		unsigned int read = __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
		if ((status & PS2_ERROR) || write - read >= sizeof(ring)) {
			__atomic_store_n(&dropped, 1, __ATOMIC_RELEASE);
			continue;
		}
		ring[write % sizeof(ring)] = byte;
		__atomic_store_n(&head, write + 1, __ATOMIC_RELEASE);
	}
	__atomic_store_n(&controller_irq_lock, 0, __ATOMIC_RELEASE);
	return claimed;
}

/* Both controller IRQs use the serialized shared-output-buffer drain. */
static bool
ps2_mouse_interrupt(void *context)
{
	return ps2_interrupt(context);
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

static bool
ps2_mouse_reply(uint8_t *reply)
{
	for (unsigned int i = 0; i < 5000; ++i) {
		uint8_t status = inb(PS2_STATUS);
		if (status == 0xff) {
			return false;
		}
		if (status & PS2_OBF) {
			uint8_t value = inb(PS2_DATA);
			if (status & PS2_AUX) {
				*reply = value;
				return true;
			}
		}
		delay(10);
	}
	return false;
}

static bool
ps2_mouse_command(uint8_t command)
{
	for (unsigned int attempt = 0; attempt < 3; ++attempt) {
		uint8_t reply;
		if (!ps2_write(PS2_COMMAND, 0xd4) ||
		    !ps2_write(PS2_DATA, command) ||
		    !ps2_mouse_reply(&reply)) {
			return false;
		}
		if (reply == 0xfa) {
			return true;
		}
		if (reply != 0xfe) {
			return false;
		}
	}
	return false;
}

static bool
ps2_mouse_init(void)
{
	/* The auxiliary port is standard on PC i8042s; allow an explicit opt-out. */
	unsigned int enabled = 1;
	PE_parse_boot_argn("pear_ps2_mouse", &enabled, sizeof(enabled));
	if (!enabled) {
		return false;
	}
	if (!ps2_write(PS2_COMMAND, 0xa7)) {
		printf("pearOS: PS/2 mouse could not disable the auxiliary port\n");
		return false;
	}
	/* The controller config was read during keyboard setup; retain it rather
	 * than waiting for a second 8042 response while IRQ1 is already live. */
	uint8_t config = ps2_controller_config;
	config &= ~(PS2_IRQ12 | PS2_AUX);
	if (!ps2_write(PS2_COMMAND, 0x60) || !ps2_write(PS2_DATA, config) ||
	    !ps2_write(PS2_COMMAND, 0xa8) ||
	    !ps2_mouse_command(0xf6)) {
		printf("pearOS: PS/2 mouse initialization failed\n");
		return false;
	}
	/* Negotiate the common IntelliMouse wheel extension when available. */
	if (ps2_mouse_command(0xf3) && ps2_mouse_command(200) &&
	    ps2_mouse_command(0xf3) && ps2_mouse_command(100) &&
	    ps2_mouse_command(0xf3) && ps2_mouse_command(80) &&
	    ps2_mouse_command(0xf2)) {
		uint8_t id;
		if (ps2_mouse_reply(&id) && (id == 3 || id == 4)) {
			mouse_packet_size = 4;
		}
	}
	if (!pear_register_isa_irq(12, ps2_mouse_interrupt, &mouse_buttons,
	        &mouse_irq_vector)) {
		(void)ps2_write(PS2_COMMAND, 0xa7);
		printf("pearOS: PS/2 mouse IRQ12 route unavailable\n");
		return false;
	}
	if (!ps2_mouse_command(0xf4)) {
		pear_release_isa_irq(&mouse_buttons, mouse_irq_vector);
		(void)ps2_write(PS2_COMMAND, 0xa7);
		printf("pearOS: PS/2 mouse reporting could not be enabled\n");
		return false;
	}
	config |= PS2_IRQ12;
	config &= ~PS2_AUX;
	if (!ps2_write(PS2_COMMAND, 0x60) || !ps2_write(PS2_DATA, config)) {
		(void)ps2_mouse_command(0xf5);
		pear_release_isa_irq(&mouse_buttons, mouse_irq_vector);
		(void)ps2_write(PS2_COMMAND, 0xa7);
		printf("pearOS: PS/2 mouse IRQ12 could not be enabled\n");
		return false;
	}
	ps2_controller_config = config;
	mouse_irq_mode = true;
	printf("pearOS: PS/2 IRQ12 mouse ready%s\n",
	    mouse_packet_size == 4 ? " with wheel" : "");
	return true;
}

static void
ps2_mouse_emit(uint8_t buttons, int32_t dx, int32_t dy, int32_t wheel)
{
	static const uint8_t buttonUsage[] = {1, 2, 3, 4, 5};
	static bool reported;
	if (!reported && (buttons != mouse_buttons || dx || dy || wheel)) {
		reported = true;
		printf("pearOS: PS/2 HID mouse event delivered\n");
	}
	for (unsigned int bit = 0; bit < sizeof(buttonUsage); ++bit) {
		uint8_t mask = (uint8_t)(1U << bit);
		if ((buttons ^ mouse_buttons) & mask) {
			PearHIDEvent event = {
				.type = kPearHIDButton,
				.usagePage = kPearHIDButtonPage,
				.code = buttonUsage[bit],
				.source = kPearHIDSourcePS2Mouse,
				.value = (buttons & mask) ? 1 : 0,
			};
			pear_hid_publish_event(&event);
		}
	}
	mouse_buttons = buttons;
	if (dx) {
		PearHIDEvent event = {
			.type = kPearHIDRelative, .code = 0,
			.source = kPearHIDSourcePS2Mouse, .value = dx,
		};
		pear_hid_publish_event(&event);
	}
	if (dy) {
		PearHIDEvent event = {
			.type = kPearHIDRelative, .code = 1,
			.source = kPearHIDSourcePS2Mouse, .value = -dy,
		};
		pear_hid_publish_event(&event);
	}
	if (wheel) {
		PearHIDEvent event = {
			.type = kPearHIDRelative, .code = 8,
			.source = kPearHIDSourcePS2Mouse, .value = wheel,
		};
		pear_hid_publish_event(&event);
	}
}

static void
ps2_mouse_consume(uint8_t byte)
{
	if (mouse_packet_length == 0 && !(byte & 0x08)) {
		return;
	}
	mouse_packet[mouse_packet_length++] = byte;
	if (mouse_packet_length != mouse_packet_size) {
		return;
	}
	uint8_t first = mouse_packet[0];
	int32_t dx = (int8_t)mouse_packet[1];
	int32_t dy = (int8_t)mouse_packet[2];
	int32_t wheel = 0;
	uint8_t buttons = first & 0x07;
	if (first & 0x40) dx = (first & 0x10) ? -255 : 255;
	if (first & 0x80) dy = (first & 0x20) ? -255 : 255;
	if (mouse_packet_size == 4) {
		wheel = (int8_t)(mouse_packet[3] << 4) >> 4;
		if ((mouse_packet[3] & 0x30) != 0) {
			buttons |= (uint8_t)((mouse_packet[3] & 0x30) >> 1);
		}
	}
	ps2_mouse_emit(buttons, dx, dy, wheel);
	mouse_packet_length = 0;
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
	ps2_controller_active = true;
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
	ps2_controller_config = config;
	(void)ps2_mouse_init();
	printf("pearOS: PS/2 console keyboard ready\n");
	return true;

fail:
	printf("pearOS: PS/2 console keyboard unavailable; using serial\n");
	return false;
}

void
pear_ps2_keyboard_poll(void)
{
	if (__atomic_exchange_n(&hid_key_dropped, 0, __ATOMIC_ACQ_REL)) {
		virtio_keymap = (struct pear_ps2_keymap){0};
		__atomic_store_n(&hid_key_tail,
		    __atomic_load_n(&hid_key_head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
	}
	for (unsigned int i = 0; i < 64; ++i) {
		unsigned int read =
		    __atomic_load_n(&hid_key_tail, __ATOMIC_RELAXED);
		if (read == __atomic_load_n(&hid_key_head, __ATOMIC_ACQUIRE)) {
			break;
		}
		uint8_t byte = hid_key_ring[read % sizeof(hid_key_ring)];
		bool claimed = hid_key_claimed[read % sizeof(hid_key_ring)];
		__atomic_store_n(&hid_key_tail, read + 1, __ATOMIC_RELEASE);
		uint8_t chars[PEAR_PS2_MAX_BYTES];
		unsigned int count = pear_ps2_decode(&virtio_keymap, byte, chars);
		/* Keep tracking modifiers while the desktop owns translated input. */
		if (claimed || pear_hid_keyboard_claimed()) {
			continue;
		}
		for (unsigned int j = 0; j < count; ++j) {
			cons_cinput((char)chars[j]);
		}
	}
	if (!ps2_controller_active) {
		return;
	}
	/* Bound each drain for scheduling fairness; never inject mouse data. */
	if (irq_mode && __atomic_exchange_n(&dropped, 0, __ATOMIC_ACQ_REL)) {
		// A lost make/break byte invalidates modifier state and prefixes.
		keymap = (struct pear_ps2_keymap){0};
		__atomic_store_n(&tail, __atomic_load_n(&head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
	}
	if (mouse_irq_mode &&
	    __atomic_exchange_n(&mouse_dropped, 0, __ATOMIC_ACQ_REL)) {
		mouse_packet_length = 0;
		__atomic_store_n(&mouse_tail,
		    __atomic_load_n(&mouse_head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
	}
	if (mouse_irq_mode) {
		for (unsigned int i = 0; i < 64; ++i) {
			unsigned int read =
			    __atomic_load_n(&mouse_tail, __ATOMIC_RELAXED);
			if (read == __atomic_load_n(&mouse_head, __ATOMIC_ACQUIRE)) {
				break;
			}
			uint8_t byte = mouse_ring[read % sizeof(mouse_ring)];
			__atomic_store_n(&mouse_tail, read + 1, __ATOMIC_RELEASE);
			ps2_mouse_consume(byte);
		}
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
			if (status & PS2_AUX) {
				ps2_mouse_consume(byte);
				continue;
			}
			if (status & PS2_ERROR) {
				keymap = (struct pear_ps2_keymap){0};
				continue;
			}
		}
		bool claimed = ps2_keyboard_publish(byte);
		uint8_t chars[PEAR_PS2_MAX_BYTES];
		unsigned int count = pear_ps2_decode(&keymap, byte, chars);
		if (claimed) {
			continue;
		}
		for (unsigned int j = 0; j < count; ++j) {
			cons_cinput((char)chars[j]);
		}
	}
}
