/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (c) 2026 pearOS XNU Edition contributors
 *
 * x86 CPU platform driver for the bare pearOS kernel; see PearCPU.cpp for
 * the bring-up sequence and why it lives in the kernel instead of a kext.
 */

#ifndef _PEAR_CPU_H_
#define _PEAR_CPU_H_

#include <IOKit/IOCPU.h>

class PearCPU : public IOCPU {
	OSDeclareDefaultStructors(PearCPU);

public:
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;

	/* IOCPU platform hooks. */
	virtual void initCPU(bool boot) APPLE_KEXT_OVERRIDE;
	virtual void quiesceCPU(void) APPLE_KEXT_OVERRIDE;
	virtual kern_return_t startCPU(vm_offset_t start_paddr,
	    vm_offset_t arg_paddr) APPLE_KEXT_OVERRIDE;
	virtual void haltCPU(void) APPLE_KEXT_OVERRIDE;
	virtual const OSSymbol *getCPUName(void) APPLE_KEXT_OVERRIDE;

	/*
	 * Enumerate, register and start every processor described by the
	 * firmware. Called by PearPlatformExpert once the base platform is up.
	 */
	static bool startAllCPUs(IOService *platform_nub);

private:
	const OSSymbol *fCPUName;
};

#endif /* !_PEAR_CPU_H_ */
