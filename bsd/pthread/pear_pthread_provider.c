/*
 * SPDX-License-Identifier: MIT
 *
 * Copyright (c) 2026 pearOS XNU Edition contributors
 *
 * In-kernel registration of the pthread provider.
 *
 * XNU's bsd/pthread/pthread_shims.c is only half of the pthread support: the
 * kernel forwards pthread_init(), pth_proc_hashinit/delete(), the
 * bsdthread_* and psynch_* syscalls into a pthread_functions_t table that a
 * provider has to register with pthread_kext_register().
 *
 * On macOS the provider is com.apple.kec.pthread, a kernel extension built
 * from Apple's libpthread project. pearOS boots a bare mach_kernel without
 * kexts, so the same provider is compiled into the kernel image from the
 * vendored libpthread sources in bsd/pthread/libpthread/ (APSL 2.0, see
 * libpthread/README.pear). This file is the thin adapter between the two:
 * it supplies the pthread_callbacks_t (kernel functions the provider needs)
 * and registers Apple's pthread_internal_functions table.
 *
 * The registration runs as a STARTUP hook so the table is in place before
 * bsd_init() calls pthread_init(), and while the callback functions the
 * provider may use during initialisation are already available.
 */

#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/types.h>
#include <sys/proc_internal.h>
#include <sys/user.h>
#include <sys/pthread_shims.h>

#include <kern/startup.h>
#include <kern/thread.h>
#include <kern/assert.h>

#include "libpthread/kern/kern_internal.h"

/* Provided by the vendored Apple libpthread provider (kern_init.c). */
extern const struct pthread_functions_s pthread_internal_functions;
extern pthread_callbacks_t pthread_kern;

/*
 * The provider expects pthread_kern to point at a valid callback table from
 * the moment it registers. pthread_shims.c already publishes one
 * (pthread_callbacks) through pthread_kext_register(), so the provider only
 * has to be handed that same pointer; the shim does it for us.
 *
 * pearOS therefore only has to trigger the registration. Keeping this in one
 * place also makes the dependency explicit: if the provider is ever removed
 * from the build, the link fails here instead of the kernel panicking in
 * pthread_init() at boot.
 */
__startup_func
static void
pear_pthread_register_provider(void)
{
	pthread_kext_register((pthread_functions_t)&pthread_internal_functions,
	    &pthread_kern);

	/* The provider must have received the kernel callbacks. */
	assert(pthread_kern != NULL);
}
STARTUP(THREAD_CALL, STARTUP_RANK_LAST, pear_pthread_register_provider);
