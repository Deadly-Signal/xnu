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

#include "PearCPU.h"

#define super IOPlatformExpert

class PearPlatformExpert : public IOPlatformExpert {
	OSDeclareDefaultStructors(PearPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(PearPlatformExpert, IOPlatformExpert)

bool
PearPlatformExpert::start(IOService *provider)
{
	/* The base class homes the platform, sets up the power domain and
	 * publishes the top-level device tree nubs. */
	if (!super::start(provider)) {
		return false;
	}

	setProperty("pearos,platform", "generic-x86");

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
