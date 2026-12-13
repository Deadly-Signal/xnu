/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (c) 2026 pearOS XNU Edition contributors
 *
 * x86 CPU platform driver for the bare pearOS kernel.
 *
 * On macOS this role is filled by AppleACPICPU, a kext that walks the ACPI
 * namespace and registers every processor with the Mach layer. pearOS boots
 * a bare mach_kernel without kexts, so the platform expert performs the same
 * steps here:
 *
 *   1. Read the enabled processors out of the ACPI MADT (the firmware table
 *      the kernel already uses for max_cpus_from_firmware).
 *   2. Create one IOCPU object per processor so the generic PE_cpu_* hooks
 *      have a real driver object to talk to.
 *   3. Register every CPU with ml_processor_register(start = FALSE), which
 *      allocates the per-CPU data and builds the x86 topology.
 *   4. Publish the CPU count with ml_set_max_cpus(). This releases the
 *      ml_wait_max_cpus() waiters (commpage setup, VM limits) only after the
 *      topology is complete.
 *   5. Start the CPUs in logical CPU order with ml_processor_register
 *      (start = TRUE). That sorts the topology, boots the processors and
 *      finally calls ml_cpu_init_completed() for the scheduler.
 *
 * Interrupt handling is deliberately not set up here: on x86 the local APIC
 * and its IPI handler are configured by smp_init() long before IOKit starts,
 * so the per-CPU IOCPUInterruptController dance used on ARM is unnecessary.
 * The IOAPIC/platform interrupt controllers are a separate driver.
 */

#include "PearCPU.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSharedPtr.h>

extern "C" {
#include <i386/acpi.h>
#include <i386/lapic.h>
#include <i386/machine_routines.h>
#include <i386/mp.h>
#include <kern/cpu_number.h>
#include <kern/processor.h>
};

#define super IOCPU

OSDefineMetaClassAndStructors(PearCPU, IOCPU)

bool
PearCPU::start(IOService *provider)
{
	if (!super::start(provider)) {
		return false;
	}

	fCPUName = OSSymbol::withCStringNoCopy("PearCPU");
	return fCPUName != NULL;
}

void
PearCPU::initCPU(bool)
{
	/*
	 * Runs on the CPU that is being started, through PE_cpu_machine_init().
	 * smp_init() already configured the local APIC and its IPI handler, so
	 * only the IOKit-visible state changes here.
	 */
	setCPUState(kIOCPUStateRunning);
}

void
PearCPU::quiesceCPU(void)
{
	/*
	 * Nothing platform-specific to quiesce on x86: the caller
	 * (cpu_sleep()) halts the hardware thread right after this hook.
	 */
}

kern_return_t
PearCPU::startCPU(vm_offset_t start_paddr, vm_offset_t arg_paddr)
{
	/*
	 * Unused on x86: cpu_start() drives AP startup directly through
	 * intel_startCPU() and the local APIC INIT/SIPI sequence, just like
	 * PE_cpu_start_from_kext() being unimplemented in IOCPU.cpp.
	 */
	return kIOReturnUnsupported;
}

void
PearCPU::haltCPU(void)
{
	setCPUState(kIOCPUStateStopped);
}

const OSSymbol *
PearCPU::getCPUName(void)
{
	return fCPUName;
}

bool
PearCPU::startAllCPUs(IOService *platform_nub)
{
	uint32_t apic_ids[MAX_CPUS];
	PearCPU *cpus[MAX_CPUS] = {};
	uint32_t count;
	uint32_t i, j;

	if (platform_nub == NULL) {
		IOLog("PearCPU: no platform nub to attach CPUs to\n");
		return false;
	}

	count = acpi_get_enabled_processor_apic_ids(apic_ids, MAX_CPUS);
	if (count == 0) {
		IOLog("PearCPU: no enabled processors in the ACPI MADT\n");
		return false;
	}

	const uint32_t boot_apic_id = (uint32_t)cpu_to_lapic[boot_cpu_id];

	/*
	 * Sort by APIC ID, then move the boot processor to the front.
	 * cpu_topology_sort() keeps the boot CPU at logical CPU 0 and numbers
	 * the remaining CPUs in ascending APIC ID order, so this array is also
	 * the order in which the CPUs must be started.
	 */
	for (i = 1; i < count; i++) {
		uint32_t id = apic_ids[i];
		for (j = i; j > 0 && apic_ids[j - 1] > id; j--) {
			apic_ids[j] = apic_ids[j - 1];
		}
		apic_ids[j] = id;
	}
	for (i = 0; i < count; i++) {
		if (apic_ids[i] == boot_apic_id) {
			uint32_t id = apic_ids[i];
			for (j = i; j > 0; j--) {
				apic_ids[j] = apic_ids[j - 1];
			}
			apic_ids[0] = id;
			break;
		}
	}
	if (apic_ids[0] != boot_apic_id) {
		IOLog("PearCPU: boot CPU APIC ID 0x%x is not in the MADT\n", boot_apic_id);
		return false;
	}

	for (i = 0; i < count; i++) {
		cpus[i] = new PearCPU;
		if (cpus[i] == NULL || !cpus[i]->init()) {
			IOLog("PearCPU: could not allocate CPU object\n");
			return false;
		}

		cpus[i]->attach(platform_nub);
		if (!cpus[i]->start(platform_nub)) {
			IOLog("PearCPU: could not start CPU object for APIC ID 0x%x\n", apic_ids[i]);
			cpus[i]->detach(platform_nub);
			cpus[i]->release();
			cpus[i] = NULL;
			return false;
		}

		/* IOCPU hides the IORegistryEntry setProperty() overloads. */
		OSNumber *lapicId =
		    OSNumber::withNumber((unsigned long long)apic_ids[i], 32);
		if (lapicId != NULL) {
			cpus[i]->IORegistryEntry::setProperty("lapic-id", lapicId);
			lapicId->release();
		}
	}

	/*
	 * Register all processors before starting any of them. The boot CPU
	 * must be registered first: cpu_data_alloc() assigns it logical CPU 0.
	 */
	for (i = 0; i < count; i++) {
		boolean_t is_boot = apic_ids[i] == boot_apic_id;
		kern_return_t kr = ml_processor_register((cpu_id_t)cpus[i],
		    apic_ids[i], &cpus[i]->machProcessor, is_boot, FALSE);
		if (kr != KERN_SUCCESS) {
			panic("PearCPU: failed to register CPU with APIC ID 0x%x: %d",
			    apic_ids[i], kr);
		}
	}

	/*
	 * The topology is now complete, so publishing the CPU count is safe:
	 * ml_wait_max_cpus() waiters (commpage setup, VM sizing) also read
	 * machine_info.logical_cpu_max, which the registration pass filled in.
	 * AppleACPICPU publishes the same count from its interrupt controller.
	 */
	ml_set_max_cpus(count);

	for (i = 0; i < count; i++) {
		boolean_t is_boot = apic_ids[i] == boot_apic_id;
		kern_return_t kr = ml_processor_register((cpu_id_t)cpus[i],
		    apic_ids[i], &cpus[i]->machProcessor, is_boot, TRUE);

		/*
		 * A CPU above the "cpus=" limit is registered but not started;
		 * cpu_topology_start_cpu() reports that as KERN_FAILURE.
		 */
		if (kr != KERN_SUCCESS) {
			IOLog("PearCPU: APIC ID 0x%x left offline (%d)\n", apic_ids[i], kr);
			continue;
		}

		/*
		 * The first start call sorts the topology, so the logical CPU
		 * number is only final now. The driver keeps it for the
		 * per-CPU hooks (initCPU(), haltCPU() and friends).
		 */
		cpus[i]->setCPUNumber(ml_get_cpuid(apic_ids[i]));
	}

	/*
	 * ml_processor_register() normally reports completion when the last
	 * logical CPU number is started. Topology sorting can leave that
	 * implementation detail out of step with our firmware-ordered start
	 * loop, so report once more here after every CPU has been attempted.
	 * The machine layer makes this callback idempotent.
	 */
	ml_cpu_init_completed();

	platform_nub->cpusRunning();
	IOService::publishResource(gIOAllCPUInitializedKey, kOSBooleanTrue);

	IOLog("PearCPU: %u processor(s) registered\n", count);

	return true;
}
