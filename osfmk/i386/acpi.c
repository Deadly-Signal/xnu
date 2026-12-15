/*
 * Copyright (c) 2000-2021 Apple Inc. All rights reserved.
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

#include <i386/pmap.h>
#include <i386/proc_reg.h>
#include <i386/mp_desc.h>
#include <i386/misc_protos.h>
#include <i386/mp.h>
#include <i386/cpu_data.h>
#if CONFIG_MTRR
#include <i386/mtrr.h>
#endif
#if HYPERVISOR
#include <kern/hv_support.h>
#endif
#if CONFIG_VMX
#include <i386/vmx/vmx_cpu.h>
#endif
#include <i386/ucode.h>
#include <i386/acpi.h>
#include <i386/fpu.h>
#include <i386/lapic.h>
#include <i386/mp.h>
#include <i386/mp_desc.h>
#include <i386/serial_io.h>
#if CONFIG_MCA
#include <i386/machine_check.h>
#endif
#include <i386/pmCPU.h>

#include <i386/tsc.h>

#define UINT64 uint64_t
#define UINT32 uint32_t
#define UINT16 uint16_t
#define UINT8 uint8_t
#define RSDP_VERSION_ACPI10     0
#define RSDP_VERSION_ACPI20     2
#include <acpi/Acpi.h>
#include <acpi/Acpi_v1.h>
#include <pexpert/i386/efi.h>

#include <kern/cpu_data.h>
#include <kern/machine.h>
#include <kern/timer_queue.h>
#include <console/serial_protos.h>
#include <machine/pal_routines.h>
#include <machine/machine_cpc.h>
#include <vm/vm_page.h>

#if HIBERNATION
#include <IOKit/IOHibernatePrivate.h>
#include <vm/vm_kern_xnu.h>
#endif
#include <IOKit/IOPlatformExpert.h>
#include <sys/kdebug.h>

#if KPERF
#include <kperf/kptimer.h>
#endif /* KPERF */

#if CONFIG_SLEEP
extern void     acpi_sleep_cpu(acpi_sleep_callback, void * refcon);
extern void     acpi_wake_prot(void);
#endif
extern kern_return_t IOCPURunPlatformQuiesceActions(void);
extern kern_return_t IOCPURunPlatformActiveActions(void);
extern kern_return_t IOCPURunPlatformHaltRestartActions(uint32_t message);

extern void     fpinit(void);

#if DEVELOPMENT || DEBUG
#define DBG(x...) kprintf(x)
#else
#define DBG(x...)
#endif

vm_offset_t
acpi_install_wake_handler(void)
{
#if CONFIG_SLEEP
	install_real_mode_bootstrap(acpi_wake_prot);
	return REAL_MODE_BOOTSTRAP_OFFSET;
#else
	return 0;
#endif
}

#if CONFIG_SLEEP

unsigned int            save_kdebug_enable = 0;
static uint64_t         acpi_sleep_abstime;
static uint64_t         acpi_idle_abstime;
static uint64_t         acpi_wake_abstime, acpi_wake_postrebase_abstime;
boolean_t               deep_idle_rebase = TRUE;

#if HIBERNATION
struct acpi_hibernate_callback_data {
	acpi_sleep_callback func;
	void *refcon;
};
typedef struct acpi_hibernate_callback_data acpi_hibernate_callback_data_t;

static void
acpi_hibernate(void *refcon)
{
	uint32_t mode;

	acpi_hibernate_callback_data_t *data =
	    (acpi_hibernate_callback_data_t *)refcon;

	if (current_cpu_datap()->cpu_hibernate) {
		mode = hibernate_write_image();

		if (mode == kIOHibernatePostWriteHalt) {
			// off
			HIBLOG("power off\n");
			IOCPURunPlatformHaltRestartActions(kPEHaltCPU);
			if (PE_halt_restart) {
				(*PE_halt_restart)(kPEHaltCPU);
			}
		} else if (mode == kIOHibernatePostWriteRestart) {
			// restart
			HIBLOG("restart\n");
			IOCPURunPlatformHaltRestartActions(kPERestartCPU);
			if (PE_halt_restart) {
				(*PE_halt_restart)(kPERestartCPU);
			}
		} else {
			// sleep
			HIBLOG("sleep\n");

			// should we come back via regular wake, set the state in memory.
			cpu_datap(0)->cpu_hibernate = 0;
		}
	}

#if CONFIG_VMX
	vmx_suspend();
#endif
	kdebug_enable = 0;

	IOCPURunPlatformQuiesceActions();

	acpi_sleep_abstime = mach_absolute_time();

	(data->func)(data->refcon);

	/* should never get here! */
}
#endif /* HIBERNATION */
#endif /* CONFIG_SLEEP */

extern void                     slave_pstart(void);

void
acpi_sleep_kernel(acpi_sleep_callback func, void *refcon)
{
#if HIBERNATION
	acpi_hibernate_callback_data_t data;
#endif
	boolean_t did_hibernate;
	cpu_data_t *cdp = current_cpu_datap();
	unsigned int    cpu;
	kern_return_t   rc;
	unsigned int    my_cpu;
	uint64_t        start;
	uint64_t        elapsed = 0;
	uint64_t        elapsed_trace_start = 0;

	my_cpu = cpu_number();
	kprintf("acpi_sleep_kernel hib=%d, cpu=%d\n", cdp->cpu_hibernate,
	    my_cpu);

	/* Get all CPUs to be in the "off" state */
	for (cpu = 0; cpu < real_ncpus; cpu += 1) {
		if (cpu == my_cpu) {
			continue;
		}
		rc = pmCPUExitHaltToOff(cpu);
		if (rc != KERN_SUCCESS) {
			panic("Error %d trying to transition CPU %d to OFF",
			    rc, cpu);
		}
	}

	/* shutdown local APIC before passing control to firmware */
	lapic_shutdown(true);

#if HIBERNATION
	data.func = func;
	data.refcon = refcon;
#endif

#if CONFIG_CPU_COUNTERS
	cpc_cpu_transition(CPC_CPU_OFFLINE, cdp);
#endif /* CONFIG_CPU_COUNTERS */
#if KPERF
	kptimer_stop_curcpu();
#endif /* KPERF */

	/* Save power management timer state */
	pmTimerSave();

#if HYPERVISOR
	/* Notify hypervisor that we are about to sleep */
	hv_suspend();
#endif

	/*
	 * Enable FPU/SIMD unit for potential hibernate acceleration
	 */
	clear_ts();

	KDBG(IOKDBG_CODE(DBG_HIBERNATE, 0) | DBG_FUNC_START);

	save_kdebug_enable = kdebug_enable;
	kdebug_enable = 0;

	acpi_sleep_abstime = mach_absolute_time();

#if CONFIG_SLEEP
	/*
	 * Save master CPU state and sleep platform.
	 * Will not return until platform is woken up,
	 * or if sleep failed.
	 */
	uint64_t old_cr3 = x86_64_pre_sleep();
#if HIBERNATION
	acpi_sleep_cpu(acpi_hibernate, &data);
#else
#if CONFIG_VMX
	vmx_suspend();
#endif
	acpi_sleep_cpu(func, refcon);
#endif

	acpi_wake_abstime = mach_absolute_time();
	/* Rebase TSC->absolute time conversion, using timestamp
	 * recorded before sleep.
	 */
	rtc_nanotime_init(acpi_sleep_abstime);
	acpi_wake_postrebase_abstime = start = mach_absolute_time();
	assert(start >= acpi_sleep_abstime);

	x86_64_post_sleep(old_cr3);

#endif /* CONFIG_SLEEP */

	/* Reset UART if kprintf is enabled.
	 * However kprintf should not be used before rtc_sleep_wakeup()
	 * for compatibility with firewire kprintf.
	 */

	if (false == disable_serial_output) {
		pal_serial_init();
	}

#if HIBERNATION
	if (current_cpu_datap()->cpu_hibernate) {
		did_hibernate = TRUE;
	} else
#endif
	{
		did_hibernate = FALSE;
	}

	/* Re-enable fast syscall */
	cpu_syscall_init(current_cpu_datap());

#if CONFIG_MCA
	/* Re-enable machine check handling */
	mca_cpu_init();
#endif

#if CONFIG_MTRR
	/* restore MTRR settings */
	mtrr_update_cpu();
#endif

	/* update CPU microcode and apply CPU workarounds */
	ucode_update_wake_and_apply_cpu_was();

#if CONFIG_MTRR
	/* set up PAT following boot processor power up */
	pat_init();
#endif

#if CONFIG_VMX
	/*
	 * Restore VT mode
	 */
	vmx_resume(did_hibernate);
#endif

	/*
	 * Go through all of the CPUs and mark them as requiring
	 * a full restart.
	 */
	pmMarkAllCPUsOff();


	/* re-enable and re-init local apic (prior to starting timers) */
	if (lapic_probe()) {
		lapic_configure(true);
	}

#if KASAN
	/*
	 * The sleep implementation uses indirect noreturn calls, so we miss stack
	 * unpoisoning. Do it explicitly.
	 */
	kasan_unpoison_curstack(true);
#endif

	elapsed += mach_absolute_time() - start;

	rtc_decrementer_configure();
	kdebug_enable = save_kdebug_enable;

	if (kdebug_enable == 0) {
		elapsed_trace_start += kdebug_wake();
	}
	start = mach_absolute_time();

	/* Reconfigure FP/SIMD unit */
	init_fpu();
	clear_ts();


#if HYPERVISOR
	/* Notify hypervisor that we are about to resume */
	hv_resume();
#endif

	IOCPURunPlatformActiveActions();

	KDBG(IOKDBG_CODE(DBG_HIBERNATE, 0) | DBG_FUNC_END, start, elapsed,
	    elapsed_trace_start, acpi_wake_abstime);

	/* Restore power management register state */
	pmCPUMarkRunning(current_cpu_datap());

	/* Restore power management timer state */
	pmTimerRestore();

	/* Restart timer interrupts */
	rtc_timer_start();

#if CONFIG_CPU_COUNTERS
	cpc_cpu_transition(CPC_CPU_ONLINE, cdp);
#endif /* CONFIG_CPU_COUNTERS */
#if KPERF
	kptimer_curcpu_up();
#endif /* KPERF */

#if HIBERNATION
	kprintf("ret from acpi_sleep_cpu hib=%d\n", did_hibernate);
#endif /* HIBERNATION */

#if CONFIG_SLEEP
	/* Because we don't save the bootstrap page, and we share it
	 * between sleep and mp slave init, we need to recreate it
	 * after coming back from sleep or hibernate */
	install_real_mode_bootstrap(slave_pstart);
#endif /* CONFIG_SLEEP */
}

void
ml_hibernate_active_pre(void)
{
#if HIBERNATION
	hibernate_rebuild_vm_structs();
#endif /* HIBERNATION */
}

void
ml_hibernate_active_post(void)
{
#if HIBERNATION
	if (current_cpu_datap()->cpu_hibernate) {
		KDBG(IOKDBG_CODE(DBG_HIBERNATE, 2) | DBG_FUNC_START);
		hibernate_machine_init();
		KDBG(IOKDBG_CODE(DBG_HIBERNATE, 2) | DBG_FUNC_END);
		current_cpu_datap()->cpu_hibernate = 0;
	}
#endif /* HIBERNATION */
}

/*
 * acpi_idle_kernel is called by the ACPI Platform kext to request the kernel
 * to idle the boot processor in the deepest C-state for S0 sleep. All slave
 * processors are expected already to have been offlined in the deepest C-state.
 *
 * The contract with ACPI is that although the kernel is called with interrupts
 * disabled, interrupts may need to be re-enabled to dismiss any pending timer
 * interrupt. However, the callback function will be called once this has
 * occurred and interrupts are guaranteed to be disabled at that time,
 * and to remain disabled during C-state entry, exit (wake) and return
 * from acpi_idle_kernel.
 */
void
acpi_idle_kernel(acpi_sleep_callback func, void *refcon)
{
	boolean_t       istate = ml_get_interrupts_enabled();

	kprintf("acpi_idle_kernel, cpu=%d, interrupts %s\n",
	    cpu_number(), istate ? "enabled" : "disabled");

	assert(cpu_number() == boot_cpu_id);

#if CONFIG_CPU_COUNTERS
	cpc_cpu_transition(CPC_CPU_OFFLINE, cpu_datap(0));
#endif /* CONFIG_CPU_COUNTERS */
#if KPERF
	kptimer_stop_curcpu();
#endif /* KPERF */

	/* Cancel any pending deadline */
	setPop(0);
	while (lapic_is_interrupting(LAPIC_TIMER_VECTOR)
#if CONFIG_CPU_COUNTERS
	    || lapic_is_interrupting(LAPIC_VECTOR(PERFCNT))
#endif /* CONFIG_CPU_COUNTERS */
	    ) {
		(void) ml_set_interrupts_enabled(TRUE);
		setPop(0);
		ml_set_interrupts_enabled(FALSE);
	}

	if (current_cpu_datap()->cpu_hibernate) {
		/* Call hibernate_write_image() to put disk to low power state */
		hibernate_write_image();
		cpu_datap(0)->cpu_hibernate = 0;
	}

	/*
	 * Call back to caller to indicate that interrupts will remain
	 * disabled while we deep idle, wake and return.
	 */
	IOCPURunPlatformQuiesceActions();

	func(refcon);

	acpi_idle_abstime = mach_absolute_time();

	KERNEL_DEBUG_CONSTANT(
		MACHDBG_CODE(DBG_MACH_SCHED, MACH_DEEP_IDLE) | DBG_FUNC_START,
		acpi_idle_abstime, deep_idle_rebase, 0, 0, 0);

	/*
	 * Disable tracing during S0-sleep
	 * unless overridden by sysctl -w tsc.deep_idle_rebase=0
	 */
	if (deep_idle_rebase) {
		save_kdebug_enable = kdebug_enable;
		kdebug_enable = 0;
	}

	/*
	 * Call into power-management to enter the lowest C-state.
	 * Note when called on the boot processor this routine will
	 * return directly when awoken.
	 */
	pmCPUHalt(PM_HALT_SLEEP);

	/*
	 * Get wakeup time relative to the TSC which has progressed.
	 * Then rebase nanotime to reflect time not progressing over sleep
	 * - unless overriden so that tracing can occur during deep_idle.
	 */
	acpi_wake_abstime = mach_absolute_time();
	if (deep_idle_rebase) {
		rtc_sleep_wakeup(acpi_idle_abstime);
		kdebug_enable = save_kdebug_enable;
	}
	acpi_wake_postrebase_abstime = mach_absolute_time();
	assert(mach_absolute_time() >= acpi_idle_abstime);

	KERNEL_DEBUG_CONSTANT(
		MACHDBG_CODE(DBG_MACH_SCHED, MACH_DEEP_IDLE) | DBG_FUNC_END,
		acpi_wake_abstime, acpi_wake_abstime - acpi_idle_abstime, 0, 0, 0);

#if CONFIG_CPU_COUNTERS
	cpc_cpu_transition(CPC_CPU_ONLINE, cpu_datap(0));
#endif /* CONFIG_CPU_COUNTERS */

	/* Like S3 sleep, turn on tracing if trace_wake boot-arg is present */
	if (kdebug_enable == 0) {
		kdebug_wake();
	}

	IOCPURunPlatformActiveActions();

	/* Restart timer interrupts */
	rtc_timer_start();
}

extern char real_mode_bootstrap_end[];
extern char real_mode_bootstrap_base[];

void
install_real_mode_bootstrap(void *prot_entry)
{
	/*
	 * Copy the boot entry code to the real-mode vector area REAL_MODE_BOOTSTRAP_OFFSET.
	 * This is in page 1 which has been reserved for this purpose by
	 * machine_startup() from the boot processor.
	 * The slave boot code is responsible for switching to protected
	 * mode and then jumping to the common startup, _start().
	 */
	bcopy_phys(kvtophys((vm_offset_t) real_mode_bootstrap_base),
	    (addr64_t) REAL_MODE_BOOTSTRAP_OFFSET,
	    real_mode_bootstrap_end - real_mode_bootstrap_base);

	/*
	 * Set the location at the base of the stack to point to the
	 * common startup entry.
	 */
	ml_phys_write_word(
		PROT_MODE_START + REAL_MODE_BOOTSTRAP_OFFSET,
		(unsigned int)kvtophys((vm_offset_t)prot_entry));

	/* Flush caches */
	__asm__("wbinvd");
}

boolean_t
ml_recent_wake(void)
{
	uint64_t ctime = mach_absolute_time();
	assert(ctime > acpi_wake_postrebase_abstime);
	return (ctime - acpi_wake_postrebase_abstime) < 5 * NSEC_PER_SEC;
}

static uint8_t
cksum8(uint8_t *ptr, uint32_t size)
{
	uint8_t sum = 0;
	uint32_t i;

	for (i = 0; i < size; i++) {
		sum += ptr[i];
	}

	return sum;
}

/*
 * Parameterized search for a specified table given an sdtp (either RSDT or XSDT).
 * Note that efiboot does not modify the addresses of tables in the RSDT or XSDT
 * TableOffsetEntry array, so we do not need to "convert" from efiboot virtual to
 * physical.
 */
#define SEARCH_FOR_ACPI_TABLE(sdtp, signature, entry_type) \
{                                                                                               \
	uint32_t i, pointer_count;                                                              \
                                                                                                \
	/* Walk the list of tables in the *SDT, looking for the signature passed in */          \
	pointer_count = ((sdtp)->Length - sizeof(ACPI_TABLE_HEADER)) / sizeof(entry_type);      \
                                                                                                \
	for (i = 0; i < pointer_count; i++) {                                                   \
	        ACPI_TABLE_HEADER *next_table =                                                 \
	                (ACPI_TABLE_HEADER *)PHYSMAP_PTOV(                                      \
	                        (uintptr_t)(sdtp)->TableOffsetEntry[i]);                        \
	        if (strncmp(&next_table->Signature[0], (signature), 4) == 0) {                  \
	/* \
	 * Checksum the table first, then return it if the checksum \
	 * is valid. \
	 */                                                                                     \
	                if (cksum8((uint8_t *)next_table, next_table->Length) == 0) {           \
	                        return next_table;                                              \
	                } else {                                                                \
	                        DBG("Invalid checksum for table [%s]@0x%lx!\n", (signature),    \
	                            (unsigned long)(sdtp)->TableOffsetEntry[i]);                \
	                        return NULL;                                                    \
	                }                                                                       \
	        }                                                                               \
	}                                                                                       \
                                                                                                \
	return NULL;                                                                            \
}

static ACPI_TABLE_HEADER *
acpi_find_table_via_xsdt(XSDT_DESCRIPTOR *xsdtp, const char *signature)
{
	SEARCH_FOR_ACPI_TABLE(xsdtp, signature, UINT64);
}

static ACPI_TABLE_HEADER *
acpi_find_table_via_rsdt(RSDT_DESCRIPTOR *rsdtp, const char *signature)
{
	SEARCH_FOR_ACPI_TABLE(rsdtp, signature, UINT32);
}

/*
 * Returns a pointer to an ACPI table header corresponding to the table
 * whose signature is passed in, or NULL if no such table could be found.
 */
static ACPI_TABLE_HEADER *
acpi_find_table(uintptr_t rsdp_physaddr, const char *signature)
{
	static RSDP_DESCRIPTOR *rsdp = NULL;
	static XSDT_DESCRIPTOR *xsdtp = NULL;
	static RSDT_DESCRIPTOR *rsdtp = NULL;

	if (signature == NULL) {
		DBG("Invalid NULL signature passed to acpi_find_table\n");
		return NULL;
	}

	/*
	 * RSDT or XSDT is required; without it, we cannot locate other tables.
	 */
	if (__improbable(rsdp == NULL || (rsdtp == NULL && xsdtp == NULL))) {
		rsdp = PHYSMAP_PTOV(rsdp_physaddr);

		/* Verify RSDP signature */
		if (__improbable(strncmp((void *)rsdp, "RSD PTR ", 8) != 0)) {
			DBG("RSDP signature mismatch: Aborting acpi_find_table\n");
			rsdp = NULL;
			return NULL;
		}

		/* Verify RSDP checksum */
		if (__improbable(cksum8((uint8_t *)rsdp, sizeof(RSDP_DESCRIPTOR)) != 0)) {
			DBG("RSDP@0x%lx signature mismatch: Aborting acpi_find_table\n",
			    (unsigned long)rsdp_physaddr);
			rsdp = NULL;
			return NULL;
		}

		/* Ensure the revision of the RSDP indicates the presence of an RSDT or XSDT */
		if (__improbable(rsdp->Revision >= RSDP_VERSION_ACPI20 && rsdp->XsdtPhysicalAddress == 0ULL)) {
			DBG("RSDP XSDT Physical Address is 0!: Aborting acpi_find_table\n");
			rsdp = NULL;
			return NULL;
		} else if (__probable(rsdp->Revision >= RSDP_VERSION_ACPI20)) {
			/* XSDT (with 64-bit pointers to tables) */
			rsdtp = NULL;
			xsdtp = PHYSMAP_PTOV(rsdp->XsdtPhysicalAddress);
			if (cksum8((uint8_t *)xsdtp, xsdtp->Length) != 0) {
				DBG("ERROR: XSDT@0x%lx checksum is non-zero; not using this XSDT\n",
				    (unsigned long)rsdp->XsdtPhysicalAddress);
				xsdtp = NULL;
				return NULL;
			}
		} else if (__improbable(rsdp->Revision == RSDP_VERSION_ACPI10 && rsdp->RsdtPhysicalAddress == 0)) {
			DBG("RSDP RSDT Physical Address is 0!: Aborting acpi_find_table\n");
			rsdp = NULL;
			return NULL;
		} else if (__improbable(rsdp->Revision == RSDP_VERSION_ACPI10)) {
			/* RSDT (with 32-bit pointers to tables) */
			xsdtp = NULL;
			rsdtp = PHYSMAP_PTOV((uintptr_t)rsdp->RsdtPhysicalAddress);
			if (cksum8((uint8_t *)rsdtp, rsdtp->Length) != 0) {
				DBG("ERROR: RSDT@0x%lx checksum is non-zero; not using this RSDT\n",
				    (unsigned long)rsdp->RsdtPhysicalAddress);
				rsdtp = NULL;
				return NULL;
			}
		} else {
			DBG("Unrecognized RSDP Revision (0x%x): Aborting acpi_find_table\n",
			    rsdp->Revision);
			rsdp = NULL;
			return NULL;
		}
	}

	assert(xsdtp != NULL || rsdtp != NULL);

	if (__probable(xsdtp != NULL)) {
		return acpi_find_table_via_xsdt(xsdtp, signature);
	} else if (rsdtp != NULL) {
		return acpi_find_table_via_rsdt(rsdtp, signature);
	}

	return NULL;
}

int
acpi_has_8042(void)
{
	uint64_t rsdp_physaddr = efi_get_rsdp_physaddr();
	if (!rsdp_physaddr) {
		return false;
	}
	const FADT_DESCRIPTOR *fadt =
	    (const FADT_DESCRIPTOR *)acpi_find_table(rsdp_physaddr, FADT_SIG);
	/* The IA-PC boot architecture flags are defined in ACPI 2.0+. */
	return fadt && fadt->Revision >= FADT2_MINUS_REVISION_ID &&
	       fadt->Length >= __builtin_offsetof(FADT_DESCRIPTOR, IapcBootArch) +
	       sizeof(fadt->IapcBootArch) &&
	       (fadt->IapcBootArch & BAF_8042_KEYBOARD_CONTROLLER) != 0;
}

/* The PCI platform only owns unclaimed GSIs above the ISA range.
 * Reserve SCI, interrupt source overrides and NMI sources for ACPI/ISA.
 * Never walk malformed MADT subtable lengths. */
static const MULTIPLE_APIC_TABLE *
pear_madt(void)
{
	uint64_t rsdp = efi_get_rsdp_physaddr();
	if (!rsdp) return NULL;
	const MULTIPLE_APIC_TABLE *madt =
	    (const MULTIPLE_APIC_TABLE *)acpi_find_table(rsdp, ACPI_SIG_MADT);
	if (!madt || madt->Length < sizeof(*madt) || madt->Length > 1024 * 1024)
		return NULL;
	return madt;
}

uint32_t
acpi_get_ioapics(struct pear_ioapic_info *info, uint32_t capacity)
{
	const MULTIPLE_APIC_TABLE *madt = pear_madt();
	if (!madt || !info || !capacity) return 0;
	const uint8_t *p = (const uint8_t *)(madt + 1);
	const uint8_t *end = (const uint8_t *)madt + madt->Length;
	uint32_t count = 0;
	while (p < end) {
		if (end - p < 2 || p[1] < 2 || end - p < p[1]) return 0;
		if (p[0] == APIC_IO) {
			if (p[1] < sizeof(MADT_IO_APIC) || count == capacity) return 0;
			const MADT_IO_APIC *io = (const MADT_IO_APIC *)p;
			if (!io->Address || (io->Address & 0xfff)) return 0;
			for (uint32_t i = 0; i < count; ++i)
				if (info[i].address == io->Address || info[i].gsi_base == io->Interrupt ||
				    info[i].id == io->IoApicId)
					return 0;
			info[count].address = io->Address;
			info[count].id = io->IoApicId;
			info[count++].gsi_base = io->Interrupt;
		}
		p += p[1];
	}
	return count;
}

int
acpi_pci_gsi_allowed(uint32_t gsi)
{
	if (gsi < 16) return 0;
	const MULTIPLE_APIC_TABLE *madt = pear_madt();
	uint64_t rsdp = efi_get_rsdp_physaddr();
	const FADT_DESCRIPTOR *fadt = rsdp ?
	    (const FADT_DESCRIPTOR *)acpi_find_table(rsdp, FADT_SIG) : NULL;
	if (!madt || !fadt || fadt->Length < __builtin_offsetof(FADT_DESCRIPTOR, SciInt) + sizeof(fadt->SciInt)
	    || gsi == fadt->SciInt) return 0;
	const uint8_t *p = (const uint8_t *)(madt + 1);
	const uint8_t *end = (const uint8_t *)madt + madt->Length;
	while (p < end) {
		if (end - p < 2 || p[1] < 2 || end - p < p[1]) return 0;
		if (p[0] == APIC_XRUPT_OVERRIDE) {
			if (p[1] < sizeof(MADT_INTERRUPT_OVERRIDE)) return 0;
			if (((const MADT_INTERRUPT_OVERRIDE *)p)->Interrupt == gsi) return 0;
		} else if (p[0] == APIC_NMI) {
			if (p[1] < sizeof(MADT_NMI_SOURCE)) return 0;
			if (((const MADT_NMI_SOURCE *)p)->Interrupt == gsi) return 0;
		}
		p += p[1];
	}
	return 1;
}

static int
acpi_legacy_irq_route(uint32_t irq, bool sci, uint32_t *gsi, uint32_t *flags)
{
	if ((!sci && irq >= 16) || !gsi || !flags) return 0;
	const MULTIPLE_APIC_TABLE *madt = pear_madt();
	uint64_t rsdp = efi_get_rsdp_physaddr();
	const FADT_DESCRIPTOR *fadt = rsdp ?
	    (const FADT_DESCRIPTOR *)acpi_find_table(rsdp, FADT_SIG) : NULL;
	if (!madt || !fadt ||
	    fadt->Length < __builtin_offsetof(FADT_DESCRIPTOR, SciInt) + sizeof(fadt->SciInt) ||
	    (sci ? irq != fadt->SciInt : irq == fadt->SciInt)) return 0;
	uint32_t result = irq, mode = sci ? 3U : 0U;
	bool found = false;
	const uint8_t *end = (const uint8_t *)madt + madt->Length;
	for (const uint8_t *p = (const uint8_t *)(madt + 1); p < end; p += p[1]) {
		if (end - p < 2 || p[1] < 2 || end - p < p[1]) return 0;
		if (p[0] != APIC_XRUPT_OVERRIDE) continue;
		if (p[1] < sizeof(MADT_INTERRUPT_OVERRIDE)) return 0;
		const MADT_INTERRUPT_OVERRIDE *iso = (const MADT_INTERRUPT_OVERRIDE *)p;
		if (iso->Bus != 0 || iso->Source != irq) continue;
		if (found || iso->Polarity == 2 || iso->TriggerMode == 2 ||
		    iso->Reserved1 || (p[8] & 0xf0)) return 0;
		found = true;
		result = iso->Interrupt;
		mode = ((iso->TriggerMode == 3 || (sci && !iso->TriggerMode)) ? 1U : 0U) |
		    ((iso->Polarity == 3 || (sci && !iso->Polarity)) ? 2U : 0U);
	}
	if ((!sci && result == fadt->SciInt) || (sci && !(mode & 1))) return 0;
	for (const uint8_t *p = (const uint8_t *)(madt + 1); p < end; p += p[1]) {
		if (p[0] == APIC_NMI) {
			if (p[1] < sizeof(MADT_NMI_SOURCE) ||
			    ((const MADT_NMI_SOURCE *)p)->Interrupt == result) return 0;
		} else if (p[0] == APIC_XRUPT_OVERRIDE) {
			const MADT_INTERRUPT_OVERRIDE *iso = (const MADT_INTERRUPT_OVERRIDE *)p;
			if (iso->Bus == 0 && iso->Source != irq && iso->Interrupt == result) return 0;
		}
	}
	*gsi = result;
	*flags = mode;
	return 1;
}

int
acpi_isa_irq_route(uint8_t irq, uint32_t *gsi, uint32_t *flags)
{
	return acpi_legacy_irq_route(irq, false, gsi, flags);
}

/* Prefer a valid extended GAS; never truncate a 64-bit hardware address.
 * This first SCI service only supports the standard SystemIO layout. */
static bool
pear_fixed_port(const FADT_DESCRIPTOR *fadt, uint32_t legacy, size_t gas_offset,
    unsigned length, unsigned access, uint16_t *port)
{
	uint64_t address = legacy;
	if (fadt->Length >= gas_offset + sizeof(ACPI_GENERIC_ADDRESS)) {
		const ACPI_GENERIC_ADDRESS *gas =
		    (const ACPI_GENERIC_ADDRESS *)((const uint8_t *)fadt + gas_offset);
		if (gas->Address) {
			if (gas->AddressSpaceId != 1 || gas->RegisterBitOffset != 0 ||
			    (gas->AccessWidth && gas->AccessWidth != access) ||
			    (gas->RegisterBitWidth && gas->RegisterBitWidth != length * 8))
				return false;
			address = gas->Address;
		}
	}
	if (address && (!length || address > 65536U - length ||
	    (access == 2 && (address & 1)))) return false;
	*port = (uint16_t)address;
	return true;
}

/* The resident AML owner may read only a validated, naturally aligned
 * four-byte SystemIO PM timer. Never grant writes or generic MMIO access. */
uint16_t
acpi_get_pm_timer_port(void)
{
	uint64_t rsdp = efi_get_rsdp_physaddr();
	const FADT_DESCRIPTOR *fadt = rsdp ?
	    (const FADT_DESCRIPTOR *)acpi_find_table(rsdp, FADT_SIG) : NULL;
	uint16_t port = 0;
	if (!fadt || fadt->Length < 116 || fadt->PmTmLen != 4 ||
	    (((const uint8_t *)fadt)[114] & 0x10) ||
	    !pear_fixed_port(fadt, fadt->V1_PmTmrBlk,
	        __builtin_offsetof(FADT_DESCRIPTOR, XPmTmrBlk), 4, 3, &port) ||
	    !port || (port & 3)) return 0;
	// A malformed FADT must not grant access to SCI status, command or EC ports.
	struct pear_sci_info sci;
	if (!acpi_get_fixed_sci(&sci)) return 0;
	const uint16_t ports[] = {sci.event[0], sci.event[1], sci.control[0],
	    sci.control[1], sci.gpe[0], sci.gpe[1], sci.smi_command, 0x62, 0x66,
	    0xcc0, 0xcc4, 0xcc8, 0xcd0};
	const unsigned lengths[] = {4,4,2,2,sci.gpe_length[0],sci.gpe_length[1],
	    1,1,1,4,4,4,4};
	for (unsigned i = 0; i < sizeof(ports) / sizeof(ports[0]); ++i)
		if (ports[i] && lengths[i] && port < ports[i] + lengths[i] &&
		    ports[i] < port + 4U) return 0;
	return port;
}

int
acpi_get_fixed_sci(struct pear_sci_info *info)
{
	uint64_t rsdp = efi_get_rsdp_physaddr();
	const FADT_DESCRIPTOR *fadt = rsdp ?
	    (const FADT_DESCRIPTOR *)acpi_find_table(rsdp, FADT_SIG) : NULL;
	if (!info || !fadt || fadt->Length < 116 || fadt->PwrButton ||
	    (((const uint8_t *)fadt)[114] & 0x10) || !fadt->SciInt ||
	    fadt->Pm1EvtLen != 4 || fadt->Pm1CntLen != 2)
		return 0;
	struct pear_sci_info candidate = {0};
	if (!acpi_legacy_irq_route(fadt->SciInt, true, &candidate.gsi, &candidate.flags))
		return 0;
	if (!pear_fixed_port(fadt, fadt->V1_Pm1aEvtBlk, __builtin_offsetof(FADT_DESCRIPTOR, XPm1aEvtBlk),
	    4, 2, &candidate.event[0]) ||
	    !pear_fixed_port(fadt, fadt->V1_Pm1bEvtBlk, __builtin_offsetof(FADT_DESCRIPTOR, XPm1bEvtBlk),
	    4, 2, &candidate.event[1]) ||
	    !pear_fixed_port(fadt, fadt->V1_Pm1aCntBlk, __builtin_offsetof(FADT_DESCRIPTOR, XPm1aCntBlk),
	    2, 2, &candidate.control[0]) ||
	    !pear_fixed_port(fadt, fadt->V1_Pm1bCntBlk, __builtin_offsetof(FADT_DESCRIPTOR, XPm1bCntBlk),
	    2, 2, &candidate.control[1]) ||
	    !candidate.event[0] || !candidate.control[0]) return 0;
	candidate.gpe_length[0] = fadt->Gpe0BlkLen;
	candidate.gpe_length[1] = fadt->Gpe1BlkLen;
	candidate.gpe_base[1] = fadt->Gpe1Base;
	/* Each status byte has a matching enable byte. Both blocks share
	 * the same two-hex-digit _Exx/_Lxx method namespace. */
	if (candidate.gpe_length[1] &&
	    (candidate.gpe_base[1] < candidate.gpe_length[0] * 4U ||
	    candidate.gpe_base[1] + candidate.gpe_length[1] * 4U > 256U)) return 0;
	if ((candidate.gpe_length[0] & 1) || (candidate.gpe_length[1] & 1) ||
	    candidate.gpe_length[0] > 64 || candidate.gpe_length[1] > 64 ||
	    !pear_fixed_port(fadt, fadt->V1_Gpe0Blk, __builtin_offsetof(FADT_DESCRIPTOR, XGpe0Blk),
	    candidate.gpe_length[0], 1, &candidate.gpe[0]) ||
	    !pear_fixed_port(fadt, fadt->V1_Gpe1Blk, __builtin_offsetof(FADT_DESCRIPTOR, XGpe1Blk),
	    candidate.gpe_length[1], 1, &candidate.gpe[1])) return 0;
	if (fadt->SmiCmd <= UINT16_MAX) {
		candidate.smi_command = (uint16_t)fadt->SmiCmd;
		candidate.enable_command = fadt->AcpiEnable;
	}
	/* Reject overlapping blocks before using their port addresses. */
	const uint16_t ports[] = {candidate.event[0], candidate.event[1], candidate.control[0],
	    candidate.control[1], candidate.gpe[0], candidate.gpe[1]};
	const unsigned sizes[] = {4, 4, 2, 2, candidate.gpe_length[0], candidate.gpe_length[1]};
	for (unsigned i = 0; i < 6; ++i) {
		if (i >= 4 && (!!ports[i] != !!sizes[i])) return 0;
		if (!ports[i]) continue;
		for (unsigned j = 0; j < i; ++j)
			if (ports[j] && ports[i] < ports[j] + sizes[j] &&
			    ports[j] < ports[i] + sizes[i]) return 0;
		if (candidate.smi_command >= ports[i] && candidate.smi_command < ports[i] + sizes[i])
			return 0;
	}
	*info = candidate;
	return 1;
}

/*
 * pearOS: MADT entry type 9 (ACPI 4.0 and later) describes a processor with
 * a 32-bit local x2APIC ID. The Acpi_v1.h headers shipped with XNU predate
 * it, so declare the layout here. The flags field uses the same bit
 * assignment as ACPI_MADT_LFLAGS: bit 0 means "processor enabled".
 */
#define APIC_LOCAL_X2APIC       9
typedef struct madt_local_x2apic {
	APIC_HEADER_DEF
	UINT16                  Reserved;
	UINT32                  LocalX2ApicId;
	UINT32                  Flags;
	UINT32                  Uid;
} MADT_LOCAL_X2APIC;

/*
 * Walk the MADT and collect the local APIC IDs of enabled processors.
 *
 * apic_ids may be NULL, in which case the processors are only counted.
 * Otherwise at most max_ids IDs are stored. The return value is the number
 * of IDs stored (or, with a NULL apic_ids, the total number of enabled
 * processors found).
 */
static uint32_t
acpi_collect_madt_processors(uint32_t *apic_ids, uint32_t max_ids)
{
	MULTIPLE_APIC_TABLE *madtp;
	void *end_ptr;
	APIC_HEADER *next_apic_entryp;
	uint32_t cpu_count = 0;
	uint64_t rsdp_physaddr;

	rsdp_physaddr = efi_get_rsdp_physaddr();
	if (__improbable(rsdp_physaddr == 0)) {
		DBG("acpi_collect_madt_processors: Could not get RSDP physaddr from EFI.\n");
		return 0;
	}

	madtp = (MULTIPLE_APIC_TABLE *)acpi_find_table(rsdp_physaddr, ACPI_SIG_MADT);

	if (__improbable(madtp == NULL)) {
		DBG("acpi_collect_madt_processors: Could not find the MADT.\n");
		return 0;
	}

	end_ptr = (void *)((uintptr_t)madtp + madtp->Length);
	next_apic_entryp = (APIC_HEADER *)((uintptr_t)madtp + sizeof(MULTIPLE_APIC_TABLE));

	while ((void *)next_apic_entryp < end_ptr) {
		uint32_t apic_id = 0;
		boolean_t enabled = FALSE;

		switch (next_apic_entryp->Type) {
		case APIC_PROCESSOR:
		{
			MADT_PROCESSOR_APIC *madt_procp = (MADT_PROCESSOR_APIC *)next_apic_entryp;
			apic_id = madt_procp->LocalApicId;
			enabled = madt_procp->ProcessorEnabled;
			break;
		}

		case APIC_LOCAL_X2APIC:
		{
			MADT_LOCAL_X2APIC *madt_procp = (MADT_LOCAL_X2APIC *)next_apic_entryp;
			apic_id = madt_procp->LocalX2ApicId;
			enabled = (madt_procp->Flags & 1) != 0;
			break;
		}

		default:
			DBG("Ignoring MADT entry type 0x%x length 0x%x\n", next_apic_entryp->Type,
			    next_apic_entryp->Length);
			break;
		}

		if (enabled) {
			if (apic_ids != NULL) {
				if (cpu_count >= max_ids) {
					break;
				}
				apic_ids[cpu_count] = apic_id;
			}
			cpu_count++;
		}

		/* A malformed zero-length entry would never advance the walk. */
		if (next_apic_entryp->Length == 0) {
			break;
		}
		next_apic_entryp = (APIC_HEADER *)((uintptr_t)next_apic_entryp + next_apic_entryp->Length);
	}

	return cpu_count;
}

/*
 * Returns the count of enabled logical processors present in the ACPI
 * MADT, or 0 if the MADT could not be located.
 */
uint32_t
acpi_count_enabled_logical_processors(void)
{
	return acpi_collect_madt_processors(NULL, 0);
}

uint32_t
acpi_get_enabled_processor_apic_ids(uint32_t *apic_ids, uint32_t max_ids)
{
	if (apic_ids == NULL || max_ids == 0) {
		return 0;
	}

	return acpi_collect_madt_processors(apic_ids, max_ids);
}
