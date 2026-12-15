/*
 * Copyright (c) 2000 Apple Computer, Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

#ifndef _I386_ACPI_H_
#define _I386_ACPI_H_

/*
 * ACPI (Advanced Configuration and Power Interface) support.
 */

/*
 * Wake up code linear address. Wake and MP startup copy
 * code to this physical address and then jump to the
 * address started at PROT_MODE_START. Some small amount
 * below PROT_MODE_START is used as scratch space
 */
#define PROT_MODE_START 0x800
#define REAL_MODE_BOOTSTRAP_OFFSET 0x2000

#ifndef ASSEMBLER
#include <stdbool.h>
typedef void (*acpi_sleep_callback)(void * refcon);
extern vm_offset_t acpi_install_wake_handler(void);
extern void        acpi_sleep_kernel(acpi_sleep_callback func, void * refcon);
extern void        acpi_idle_kernel(acpi_sleep_callback func, void * refcon);
void install_real_mode_bootstrap(void *prot_entry);
extern uint32_t    acpi_count_enabled_logical_processors(void);

/*
 * pearOS: collect the local APIC IDs of the enabled logical processors
 * described by the ACPI MADT, in firmware order. At most max_ids IDs are
 * written to apic_ids; the return value is the number of IDs stored. Zero
 * means the firmware tables could not be read.
 *
 * The platform CPU driver needs the IDs themselves, not just a count, to
 * register and start the processors through ml_processor_register().
 */
extern uint32_t    acpi_get_enabled_processor_apic_ids(uint32_t *apic_ids, uint32_t max_ids);

/* True only when a valid ACPI FADT advertises an i8042 controller. */
extern int acpi_has_8042(void);

/* Validated MADT IOAPIC descriptors and reserved firmware interrupts. */
struct pear_ioapic_info {
	uint32_t address;
	uint32_t gsi_base;
	uint32_t id;
};
extern uint32_t acpi_get_ioapics(struct pear_ioapic_info *info, uint32_t capacity);
extern int acpi_pci_gsi_allowed(uint32_t gsi);
/* Resolve ISA source overrides; flags: level=1, active-low=2, shared=4. */
extern int acpi_isa_irq_route(uint8_t irq, uint32_t *gsi, uint32_t *flags);

/* SystemIO SCI blocks. GPE lengths include both status and enable bytes. */
struct pear_sci_info {
	uint32_t gsi, flags;
	uint16_t event[2], control[2], gpe[2];
	uint8_t gpe_length[2], gpe_base[2];
	uint16_t smi_command;
	uint8_t enable_command;
};
extern int acpi_get_fixed_sci(struct pear_sci_info *info);
extern uint16_t acpi_get_pm_timer_port(void);

/* Exclusive legacy ISA route. Filter runs in interrupt context, must
 * acknowledge the device and must not sleep or call the routing API. */
typedef bool (*pear_irq_filter_t)(void *context);
extern bool pear_register_isa_irq(uint8_t irq, pear_irq_filter_t filter,
    void *context, uint32_t *vector);
extern void pear_release_isa_irq(void *context, uint32_t vector);
#endif  /* ASSEMBLER */

#endif /* !_I386_ACPI_H_ */
