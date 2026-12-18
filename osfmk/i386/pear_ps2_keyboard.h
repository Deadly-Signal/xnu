/* SPDX-License-Identifier: APSL-2.0 */
#ifndef _I386_PEAR_PS2_KEYBOARD_H_
#define _I386_PEAR_PS2_KEYBOARD_H_
#include <stdbool.h>
bool pear_ps2_keyboard_init(void);
void pear_ps2_keyboard_poll(void);
void pear_ps2_keyboard_hid_event(uint16_t usage_page, uint16_t usage,
    int32_t value, bool claimed);
#endif
