/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (c) 2026 pearOS XNU Edition contributors
 *
 * Minimal platform expert for a bare mach_kernel.
 *
 * macOS boots a kernel collection whose AppleACPIPlatform kext matches the
 * IOPlatformExpertDevice and drives the ACPI stack. This project boots a bare
 * Mach-O kernel without kexts, so nothing claims the platform device and
 * IOPanicPlatform terminates the boot ("Unable to find driver for this
 * platform"). PearPlatformExpert claims it with the base IOPlatformExpert
 * behaviour: enough to bring up the IORegistry, the power domain and the
 * top-level device tree nubs.
 *
 * It also starts the processors (PearCPU.cpp): without a CPU driver the
 * boot thread would wait forever in ml_wait_max_cpus().
 *
 * The remaining ACPI services (interrupt controllers, the ACPI namespace)
 * will be added here or in dedicated drivers as the platform stack grows.
 */

#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
extern "C" {
#include <i386/lapic.h>
#include <i386/machine_routines.h>
#include <kern/cpu_number.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/processor.h>
}

#include "PearCPU.h"

#define super IOPlatformExpert

class PearPlatformExpert : public IOPlatformExpert {
	OSDeclareDefaultStructors(PearPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	IOReturn callPlatformFunction(const char *, bool, void *, void *, void *, void *) override;
};

OSDefineMetaClassAndStructors(PearPlatformExpert, IOPlatformExpert)

namespace {
// External IDT entries above the syscall gates and below the local APIC range.
constexpr unsigned firstVector = 0x90;
struct Route {
	void *owner;
	uint64_t sequence;
};
Route routes[LAPIC_DEFAULT_INTERRUPT_BASE - firstVector];
IOSimpleLock *routeLock;

// The trap path encodes the CPU above the vector byte. Keep interrupt context
// independent of kext lifetimes: only touch permanent platform event storage.
void externalInterrupt(void *, void *, void *, int source)
{
	unsigned index = (source & 0xffU) - firstVector;
	if (index < sizeof(routes) / sizeof(routes[0])) {
		Route *route = &routes[index];
		IOSimpleLockLock(routeLock);
		bool active = route->owner != nullptr;
		if (active) {
			++route->sequence;
		}
		IOSimpleLockUnlock(routeLock);
		if (active) {
			thread_wakeup((event_t)route);
		}
	}
	lapic_end_of_interrupt();
}
}

IOReturn
PearPlatformExpert::callPlatformFunction(const char *name, bool wait, void *owner,
    void *vectorArg, void *addressArg, void *sequenceArg)
{
	const bool allocate = name && !strcmp(name, "PearAllocateMSI");
	const bool release = name && !strcmp(name, "PearReleaseMSI");
	if (!allocate && !release && (!name || strcmp(name, "PearWaitMSI"))) {
		return IOService::callPlatformFunction(name, wait, owner, vectorArg, addressArg, sequenceArg);
	}
	if (!routeLock || !owner || !vectorArg || (!release && !sequenceArg)) {
		return kIOReturnBadArgument;
	}
	auto *vector = static_cast<uint32_t *>(vectorArg);
	auto *sequence = static_cast<uint64_t *>(sequenceArg);
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (allocate) {
		// Physical, fixed delivery to the boot CPU (no interrupt remapping).
		unsigned apic = cpu_to_lapic[boot_cpu_id];
		if (addressArg && apic < 255 && lapic_interrupt_base == LAPIC_DEFAULT_INTERRUPT_BASE) {
			for (auto &route : routes) {
				if (!route.owner) {
					route.owner = owner;
					*sequence = route.sequence;
					*vector = firstVector + (unsigned)(&route - routes);
					*static_cast<uint32_t *>(addressArg) = 0xfee00000U | (apic << 12);
					IOSimpleLockUnlockEnableInterrupt(routeLock, state);
					return kIOReturnSuccess;
				}
			}
		}
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnNoResources;
	}
	unsigned index = *vector - firstVector;
	if (index >= sizeof(routes) / sizeof(routes[0]) || routes[index].owner != owner) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnNotOpen;
	}
	Route *route = &routes[index];
	if (release) {
		route->owner = nullptr;
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		thread_wakeup((event_t)route);
		return kIOReturnSuccess;
	}
	// Register the waiter under the same lock as the ISR's sequence change.
	// An interrupt delivered before the wait is consumed without blocking.
	// A wake from an earlier generation can race a fast consumer on a
	// different CPU. Check the predicate again without extending the timeout.
	uint64_t deadline;
	clock_interval_to_deadline(5, NSEC_PER_SEC, &deadline);
	while (route->owner == owner && *sequence == route->sequence) {
		wait_result_t result = assert_wait_deadline((event_t)route, THREAD_UNINT, deadline);
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		if (result == THREAD_WAITING) {
			result = thread_block(THREAD_CONTINUE_NULL);
		}
		if (result != THREAD_AWAKENED) {
			return kIOReturnTimeout;
		}
		state = IOSimpleLockLockDisableInterrupt(routeLock);
	}
	bool delivered = route->owner == owner && *sequence != route->sequence;
	if (delivered) {
		*sequence = route->sequence;
	}
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	return delivered ? kIOReturnSuccess : kIOReturnAborted;
}

bool
PearPlatformExpert::start(IOService *provider)
{
	/* The base class homes the platform, sets up the power domain and
	 * publishes the top-level device tree nubs. */
	if (!super::start(provider)) {
		return false;
	}

	setProperty("pearos,platform", "generic-x86");
	routeLock = IOSimpleLockAlloc();
	if (!routeLock) {
		return false;
	}
	ml_install_interrupt_handler(this, 0, this, externalInterrupt, nullptr);

	/*
	 * Register and start the processors. The boot thread is blocked in
	 * ml_wait_max_cpus() during commpage setup, so this must happen here,
	 * before IOKit matching moves on to the rest of the device tree.
	 */
	if (!PearCPU::startAllCPUs(provider)) {
		IOLog("PearPlatformExpert: processor bring-up failed\n");
		return false;
	}

	return true;
}
