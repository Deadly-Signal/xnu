/* SPDX-License-Identifier: APSL-2.0
 * Copyright (c) 2026 pearOS XNU Edition contributors.
 *
 * Translated PS/2 scan-code set 1 -> terminal input. No I/O or tty
 * dependencies, so host tests exercise the very same decoder.
 */
#ifndef _I386_PEAR_PS2_KEYMAP_H_
#define _I386_PEAR_PS2_KEYMAP_H_

#include <stdbool.h>
#include <stdint.h>

#define PEAR_PS2_MAX_BYTES 8

struct pear_ps2_keymap {
	bool extended;
	uint8_t pause_remaining;
	bool lshift, rshift, lctrl, rctrl, lalt, ralt;
	bool caps, caps_down, num, num_down;
};

static inline unsigned int
pear_ps2_sequence(const char *s, uint8_t out[PEAR_PS2_MAX_BYTES])
{
	unsigned int n = 0;
	while (*s && n < PEAR_PS2_MAX_BYTES) {
		out[n++] = (uint8_t)*s++;
	}
	return n;
}

static inline unsigned int
pear_ps2_decode(struct pear_ps2_keymap *state, uint8_t byte,
    uint8_t out[PEAR_PS2_MAX_BYTES])
{
	static const char normal[128] = {
		[0x01] = 27, [0x02] = '1', [0x03] = '2', [0x04] = '3',
		[0x05] = '4', [0x06] = '5', [0x07] = '6', [0x08] = '7',
		[0x09] = '8', [0x0a] = '9', [0x0b] = '0',
		[0x0c] = '-', [0x0d] = '=', [0x0e] = 127, [0x0f] = '\t',
		[0x10] = 'q', [0x11] = 'w', [0x12] = 'e', [0x13] = 'r',
		[0x14] = 't', [0x15] = 'y', [0x16] = 'u', [0x17] = 'i',
		[0x18] = 'o', [0x19] = 'p', [0x1a] = '[', [0x1b] = ']',
		[0x1c] = '\r', [0x1e] = 'a', [0x1f] = 's',
		[0x20] = 'd', [0x21] = 'f', [0x22] = 'g', [0x23] = 'h',
		[0x24] = 'j', [0x25] = 'k', [0x26] = 'l', [0x27] = ';',
		[0x28] = '\'', [0x29] = 0x60, [0x2b] = '\\',
		[0x2c] = 'z', [0x2d] = 'x', [0x2e] = 'c', [0x2f] = 'v',
		[0x30] = 'b', [0x31] = 'n', [0x32] = 'm', [0x33] = ',',
		[0x34] = '.', [0x35] = '/', [0x37] = '*', [0x39] = ' ',
		[0x4a] = '-', [0x4e] = '+',
	};
	static const char shifted[128] = {
		[0x02] = '!', [0x03] = '@', [0x04] = '#', [0x05] = '$',
		[0x06] = '%', [0x07] = '^', [0x08] = '&', [0x09] = '*',
		[0x0a] = '(', [0x0b] = ')', [0x0c] = '_', [0x0d] = '+',
		[0x1a] = '{', [0x1b] = '}', [0x27] = ':', [0x28] = '"',
		[0x29] = '~', [0x2b] = '|', [0x33] = '<', [0x34] = '>',
		[0x35] = '?',
	};
	static const char keypad[128] = {
		[0x47] = '7', [0x48] = '8', [0x49] = '9', [0x4b] = '4',
		[0x4c] = '5', [0x4d] = '6', [0x4f] = '1', [0x50] = '2',
		[0x51] = '3', [0x52] = '0', [0x53] = '.',
	};
	static const char *const nav[128] = {
		[0x47] = "\033[H", [0x48] = "\033[A", [0x49] = "\033[5~",
		[0x4b] = "\033[D", [0x4d] = "\033[C", [0x4f] = "\033[F",
		[0x50] = "\033[B", [0x51] = "\033[6~",
		[0x52] = "\033[2~", [0x53] = "\033[3~",
	};
	static const char *const fn[128] = {
		[0x3b] = "\033OP", [0x3c] = "\033OQ",
		[0x3d] = "\033OR", [0x3e] = "\033OS",
		[0x3f] = "\033[15~", [0x40] = "\033[17~",
		[0x41] = "\033[18~", [0x42] = "\033[19~",
		[0x43] = "\033[20~", [0x44] = "\033[21~",
		[0x57] = "\033[23~", [0x58] = "\033[24~",
	};

	/* Pause and Print Screen contain fake modifier bytes. */
	if (state->pause_remaining) {
		--state->pause_remaining;
		return 0;
	}
	if (byte == 0xe1) {
		state->extended = false;
		state->pause_remaining = 5;
		return 0;
	}
	if (byte == 0xe0) {
		state->extended = true;
		return 0;
	}
	bool extended = state->extended;
	state->extended = false;
	bool down = !(byte & 0x80);
	uint8_t code = byte & 0x7f;
	if (code == 0x1d) {
		if (extended) {
			state->rctrl = down;
		} else {
			state->lctrl = down;
		}
		return 0;
	}
	if (code == 0x38) {
		if (extended) {
			state->ralt = down;
		} else {
			state->lalt = down;
		}
		return 0;
	}
	if (!extended) {
		switch (code) {
		case 0x2a: state->lshift = down; return 0;
		case 0x36: state->rshift = down; return 0;
		case 0x3a:
			if (down && !state->caps_down) {
				state->caps = !state->caps;
			}
			state->caps_down = down;
			return 0;
		case 0x45:
			if (down && !state->num_down) {
				state->num = !state->num;
			}
			state->num_down = down;
			return 0;
		}
	}
	if (!down) {
		return 0;
	}
	bool shift = state->lshift || state->rshift;
	bool ctrl = state->lctrl || state->rctrl;
	bool alt = state->lalt || state->ralt;
	uint8_t ch;
	if (extended) {
		if (nav[code]) {
			return pear_ps2_sequence(nav[code], out);
		}
		switch (code) {
		case 0x1c: ch = '\r'; break;
		case 0x35: ch = '/'; break;
		default: return 0;
		}
	} else if (keypad[code]) {
		if (state->num != shift) {
			ch = (uint8_t)keypad[code];
		} else {
			return nav[code] ? pear_ps2_sequence(nav[code], out) : 0;
		}
	} else if (fn[code]) {
		return pear_ps2_sequence(fn[code], out);
	} else {
		ch = (uint8_t)normal[code];
		if (!ch) {
			return 0;
		}
		if (ch >= 'a' && ch <= 'z') {
			if (shift != state->caps) {
				ch -= 'a' - 'A';
			}
		} else if (shift && shifted[code]) {
			ch = (uint8_t)shifted[code];
		}
		if (shift && code == 0x0f) {
			return pear_ps2_sequence("\033[Z", out);
		}
	}
	/* BSD tty interprets control bytes, e.g. Ctrl-C and Ctrl-D. */
	if (ctrl) {
		if (ch >= 'a' && ch <= 'z') {
			ch -= 'a' - 1;
		} else if (ch >= '@' && ch <= '_') {
			ch &= 0x1f;
		} else if (ch == ' ' || ch == '2') {
			ch = 0;
		} else if (ch == '?') {
			ch = 127;
		}
	}
	if (alt) {
		out[0] = 27;
		out[1] = ch;
		return 2;
	}
	out[0] = ch;
	return 1;
}
#endif
