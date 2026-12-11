/*
 * Copyright (c) 2000-2003 Apple Computer, Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License.
 *
 * pearOS vendored copy (libpthread-539.100.4, see ../README.pear): the
 * include guard is renamed because XNU's own bsd/sys/pthread_internal.h uses
 * _SYS_PTHREAD_INTERNAL_H_ and is pulled in first by <sys/user.h>; sharing it
 * would silently blank out every declaration in this file. The "kern/..."
 * includes below resolve to this directory.
 * The rights granted to you under the License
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

#ifndef LIBPTHREAD_KERN_INTERNAL_H
#define LIBPTHREAD_KERN_INTERNAL_H

/*
 * pearOS: as a kext the provider was built against the SDK, which supplies
 * TargetConditionals.h. Inside XNU the kernel headers guard it with "!KERNEL"
 * for the same reason: the kernel build has no SDK header tree. Keep the
 * provider consistent with that.
 */
#if !KERNEL
#include <TargetConditionals.h>
#endif

#include <pthread/bsdthread_private.h>
#include <pthread/priority_private.h>
#include <pthread/workqueue_syscalls.h>

#ifdef KERNEL
struct ksyn_waitq_element;
#include <stdatomic.h>
/*
 * pearOS: as a kext this header was preceded by mach/kern types coming from
 * Kernel.framework's umbrella headers. Included directly from a kernel source,
 * <sys/pthread_shims.h> is the first thing to pull in <sys/user.h>, and
 * <sys/user.h> -> <sys/signalvar.h> declares setsigvec(proc_t, thread_t, ...).
 * proc_t is only declared by <sys/kernel_types.h>, which pthread_shims.h
 * includes *after* <sys/user.h>, so signalvar.h sees an unknown identifer in a
 * parameter list and parses it K&R-style, failing on "unexpected type name".
 * Pull the kernel's basic types in first so the ordering is deterministic.
 */
#include <kern/kern_types.h>
#include <sys/kernel_types.h>
#include <mach/mach_types.h>
#include <kern/thread_call.h>
#include <kern/kcdata.h>
#include <sys/pthread_shims.h>
#include <sys/queue.h>
#include <sys/proc_info.h>
#include <sys/user.h>		/* struct uthread, for the layout assertion below */

/*
 * pearOS: compiled as a kext, provider code and xnu's <sys/pthread_internal.h>
 * were never in the same translation unit, so both could define a tag named
 * `ksyn_waitq_element`: xnu reserves it as opaque space inside struct uthread's
 * uu_save union, and the provider defines the real layout. Built together, the
 * duplicate tag is a hard error, and xnu's reserve must keep its own identity
 * because the uthread layout is ABI.
 *
 * Rename the provider's tag after xnu's headers have been parsed. Every
 * provider use of `struct ksyn_waitq_element` (this header, synch_internal.h
 * and the provider's own translation units) then resolves to the private tag
 * below, while <sys/pthread_shims.h> keeps referring to xnu's opaque one. The
 * only places where the two types meet are the psynch_wait_wakeup callback
 * calls in lp_kern_synch.c, which cast explicitly.
 */
#define ksyn_waitq_element lpt_ksyn_waitq_element
#endif // KERNEL

#include "synch_internal.h"
#include "kern_trace.h"

#ifdef KERNEL
/*
 * pearOS: as a kext the provider was compiled against the SDK, so <pthread/qos.h>
 * and <pthread/qos_private.h> were available next to it. In the kernel build
 * those two headers come from this vendored tree, and <pthread/qos.h> reaches
 * for SDK-only headers (<sys/_pthread/_pthread_attr_t.h>) that xnu does not
 * ship; they are also only needed for userspace prototypes, which are already
 * inside "#ifndef KERNEL" blocks.
 *
 * The kernel side needs exactly one thing from them: _pthread_set_flags_t for
 * the _bsdthread_ctl_set_self() prototype below. xnu has the same enum as
 * workq_set_self_flags (bsd/pthread/workqueue_internal.h, which documents it as
 * matching the provider's), so reuse it instead of importing the userspace
 * headers. The kernel never calls _bsdthread_ctl_set_self through this
 * prototype; bsd/pthread/pthread_workqueue.c implements the syscall.
 */
#include <pthread/workqueue_internal.h>

typedef enum workq_set_self_flags _pthread_set_flags_t;
#else
#include "pthread/qos.h"
#include "pthread/qos_private.h"
#endif /* KERNEL */

/* pthread userspace SPI feature checking, these constants are returned from bsdthread_register,
 * as a bitmask, to inform userspace of the supported feature set. Old releases of OS X return
 * from this call either zero or -1, allowing us to return a positive number for feature bits.
 */

#define PTHREAD_FEATURE_DISPATCHFUNC	0x01		/* same as WQOPS_QUEUE_NEWSPISUPP, checks for dispatch function support */
#define PTHREAD_FEATURE_FINEPRIO		0x02		/* are fine grained prioirities available */
#define PTHREAD_FEATURE_BSDTHREADCTL	0x04		/* is the bsdthread_ctl syscall available */
#define PTHREAD_FEATURE_SETSELF			0x08		/* is the BSDTHREAD_CTL_SET_SELF command of bsdthread_ctl available */
#define PTHREAD_FEATURE_QOS_MAINTENANCE	0x10		/* is QOS_CLASS_MAINTENANCE available */
#define PTHREAD_FEATURE_RESERVED		0x20		/* burnt, shipped in OSX 10.11 & iOS 9 with partial kevent delivery support */
#define PTHREAD_FEATURE_KEVENT          0x40		/* supports direct kevent delivery */
#define PTHREAD_FEATURE_WORKLOOP          0x80		/* supports workloops */
#define PTHREAD_FEATURE_QOS_DEFAULT		0x40000000	/* the kernel supports QOS_CLASS_DEFAULT */
#define PTHREAD_FEATURE_COOPERATIVE_WORKQ	0x100		/* Supports a cooperative workqueue pool */

/* Note: These 'features' are determined by entitlement. */
#define PTHREAD_FEATURE_JIT_ALLOWLIST	0x0200		/* Enforce JIT callback allowlist */
#define PTHREAD_FEATURE_JIT_FREEZE_LATE	0x0800		/* Allow late freezing for JIT callback allowlist */
#define PTHREAD_FEATURE_JIT_ENTITLED	0x1000		/* Process is entitled for JIT */

/* userspace <-> kernel registration struct, for passing data to/from the kext during main thread init. */
struct _pthread_registration_data {
	/*
	 * version == sizeof(struct _pthread_registration_data)
	 *
	 * The structure can only grow, so we use its size as the version.
	 * Userspace initializes this to the size of its structure and the kext
	 * will copy out the version that was actually consumed.
	 *
	 * n.b. you must make sure the size of this structure isn't LP64-dependent
	 */
	uint64_t version;

	uint64_t dispatch_queue_offset; /* copy-in */
	uint64_t /* pthread_priority_t */ main_qos; /* copy-out */
	uint32_t tsd_offset; /* copy-in */
	uint32_t return_to_kernel_offset; /* copy-in */
	uint32_t mach_thread_self_offset; /* copy-in */
	mach_vm_address_t stack_addr_hint; /* copy-out */
#define _PTHREAD_REG_DEFAULT_POLICY_MASK 0xff
#define _PTHREAD_REG_DEFAULT_USE_ULOCK 0x100
#define _PTHREAD_REG_DEFAULT_USE_ADAPTIVE_SPIN 0x200
	uint32_t mutex_default_policy; /* copy-out */
	uint32_t joinable_offset_bits; /* copy-in */
	uint32_t wq_quantum_expiry_offset; /* copy-in */
} __attribute__ ((packed));

/*
 * "error" flags returned by fail condvar syscalls
 */
#define ECVCLEARED	0x100
#define ECVPREPOST	0x200

#if !defined(VARIANT_DYLD)
#define VARIANT_DYLD 0
#endif // !defined(VARIANT_DYLD)

#define PTHREAD_TARGET_OS_IOS_ONLY (TARGET_OS_IOS && !TARGET_OS_VISION)

#if (TARGET_OS_OSX || PTHREAD_TARGET_OS_IOS_ONLY) && TARGET_CPU_ARM64 && !VARIANT_DYLD
#define _PTHREAD_CONFIG_JIT_WRITE_PROTECT 1
#else
#define _PTHREAD_CONFIG_JIT_WRITE_PROTECT 0
#endif

#if _PTHREAD_CONFIG_JIT_WRITE_PROTECT && !TARGET_OS_OSX
#define _PTHREAD_CONFIG_JIT_LOCKDOWN_DEFAULT 1
#else
#define _PTHREAD_CONFIG_JIT_LOCKDOWN_DEFAULT 0
#endif

#ifdef KERNEL

/* The set of features, from the feature bits above, that we support. */
#define PTHREAD_FEATURE_SUPPORTED	( \
	PTHREAD_FEATURE_DISPATCHFUNC | \
	PTHREAD_FEATURE_FINEPRIO | \
	PTHREAD_FEATURE_BSDTHREADCTL | \
	PTHREAD_FEATURE_SETSELF | \
	PTHREAD_FEATURE_QOS_MAINTENANCE | \
	PTHREAD_FEATURE_QOS_DEFAULT | \
	PTHREAD_FEATURE_KEVENT | \
	PTHREAD_FEATURE_WORKLOOP |  \
	PTHREAD_FEATURE_COOPERATIVE_WORKQ)

extern pthread_callbacks_t pthread_kern;

struct ksyn_waitq_element {
	TAILQ_ENTRY(ksyn_waitq_element) kwe_list;	/* link to other list members */
	void *          kwe_kwqqueue;			/* queue blocked on */
	thread_t        kwe_thread;
	uint16_t        kwe_state;			/* state */
	uint16_t        kwe_flags;
	uint32_t        kwe_lockseq;			/* the sequence of the entry */
	uint32_t	kwe_count;			/* upper bound on number of matches still pending */
	uint32_t	kwe_psynchretval;		/* thread retval */
	void		*kwe_uth;			/* uthread */
};
typedef struct ksyn_waitq_element * ksyn_waitq_element_t;

/*
 * pearOS: the provider stores this structure inside struct uthread's
 * uu_save.uus_kwe reserve (xnu's bsd/sys/pthread_internal.h only knows it as
 * opaque bytes). If the provider ever grows the structure past the reserve it
 * would corrupt adjacent uthread fields, so assert the relationship here rather
 * than at runtime. Keep the reserve in xnu in sync when re-vendoring.
 *
 * Only the LP64 layout is asserted: xnu's 32-bit reserve (char[32]) predates
 * this provider and is smaller than the provider's 32-bit struct, and pearOS
 * only builds x86_64.
 */
#if __LP64__
_Static_assert(offsetof(struct ksyn_waitq_element, kwe_uth) == 48,
    "kwe_uth must sit at offset 48 on LP64 (see bsd/sys/pthread_internal.h)");
_Static_assert(sizeof(struct ksyn_waitq_element) <=
    sizeof(((struct uthread *)0)->uu_save.uus_kwe),
    "ksyn_waitq_element must fit in struct uthread's uu_save.uus_kwe reserve");
#endif

#define PTH_DEFAULT_STACKSIZE 512*1024
#define MAX_PTHREAD_SIZE 64*1024

/*
 * pearOS: upstream libpthread-539.100.4 declares
 *
 *     extern thread_t port_name_to_thread(mach_port_name_t port_name);
 *
 * because it was written against an xnu whose port_name_to_thread() had a
 * single argument. xnu-12377 has grown a port translation options parameter
 * (see osfmk/kern/thread.h), so the old one-argument prototype both conflicts
 * with the real declaration and would call the function with a garbage second
 * argument. Keep the provider's original "resolve any thread port, take a
 * reference" behaviour by using PORT_INTRANS_OPTIONS_NONE.
 */
extern thread_t port_name_to_thread(mach_port_name_t port_name,
    port_intrans_options_t options);

/* function declarations for pthread_kext.c */
void pthread_init(void);
void _pth_proc_hashinit(proc_t p);
void _pth_proc_hashdelete(proc_t p);
void pth_global_hashinit(void);
void psynch_wq_cleanup(void*, void*);

void _pthread_init(void);
int _fill_procworkqueue(proc_t p, struct proc_workqueueinfo * pwqinfo);
uint32_t _get_pwq_state_kdp(proc_t p);
void _workqueue_exit(struct proc *p);
void _workqueue_mark_exiting(struct proc *p);
void _workqueue_thread_yielded(void);
sched_call_t _workqueue_get_sched_callback(void);

int _bsdthread_create(struct proc *p, user_addr_t user_func, user_addr_t user_funcarg, user_addr_t user_stack, user_addr_t user_pthread, uint32_t flags, user_addr_t *retval);
int _bsdthread_register(struct proc *p, user_addr_t threadstart, user_addr_t wqthread, int pthsize, user_addr_t dummy_value, user_addr_t targetconc_ptr, uint64_t dispatchqueue_offset, int32_t *retval);
int _bsdthread_terminate(struct proc *p, user_addr_t stackaddr, size_t size, uint32_t kthport, uint32_t sem, int32_t *retval);
int _bsdthread_ctl_set_qos(struct proc *p, user_addr_t cmd, mach_port_name_t kport, user_addr_t tsd_priority_addr, user_addr_t arg3, int *retval);
int _bsdthread_ctl_set_self(struct proc *p, user_addr_t cmd, pthread_priority_t priority, mach_port_name_t voucher, _pthread_set_flags_t flags, int *retval);
int _bsdthread_ctl_qos_override_start(struct proc *p, user_addr_t cmd, mach_port_name_t kport, pthread_priority_t priority, user_addr_t resource, int *retval);
int _bsdthread_ctl_qos_override_end(struct proc *p, user_addr_t cmd, mach_port_name_t kport, user_addr_t resource, user_addr_t arg3, int *retval);
int _bsdthread_ctl_qos_override_dispatch(struct proc __unused *p, user_addr_t __unused cmd, mach_port_name_t kport, pthread_priority_t priority, user_addr_t arg3, int __unused *retval);
int _bsdthread_ctl_qos_override_reset(struct proc __unused *p, user_addr_t __unused cmd, user_addr_t arg1, user_addr_t arg2, user_addr_t arg3, int __unused *retval);
int _bsdthread_ctl_qos_dispatch_asynchronous_override_add(struct proc __unused *p, user_addr_t __unused cmd, mach_port_name_t kport, pthread_priority_t priority, user_addr_t resource, int __unused *retval);
int _bsdthread_ctl_qos_dispatch_asynchronous_override_reset(struct proc __unused *p, user_addr_t __unused cmd, int reset_all, user_addr_t resource, user_addr_t arg3, int __unused *retval);
int _bsdthread_ctl(struct proc *p, user_addr_t cmd, user_addr_t arg1, user_addr_t arg2, user_addr_t arg3, int *retval);
int _thread_selfid(__unused struct proc *p, uint64_t *retval);
int _workq_kernreturn(struct proc *p, int options, user_addr_t item, int arg2, int arg3, int32_t *retval);
int _workq_open(struct proc *p, int32_t *retval);

int _psynch_mutexwait(proc_t p, user_addr_t mutex,  uint32_t mgen, uint32_t  ugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_mutexdrop(proc_t p, user_addr_t mutex,  uint32_t mgen, uint32_t  ugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_cvbroad(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint64_t cvudgen, uint32_t flags, user_addr_t mutex,  uint64_t mugen, uint64_t tid, uint32_t *retval);
int _psynch_cvsignal(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint32_t cvugen, int thread_port, user_addr_t mutex,  uint64_t mugen, uint64_t tid, uint32_t flags, uint32_t * retval);
int _psynch_cvwait(proc_t p, user_addr_t cv, uint64_t cvlsgen, uint32_t cvugen, user_addr_t mutex,  uint64_t mugen, uint32_t flags, int64_t sec, uint32_t nsec, uint32_t * retval);
int _psynch_cvclrprepost(proc_t p, user_addr_t cv, uint32_t cvgen, uint32_t cvugen, uint32_t cvsgen, uint32_t prepocnt, uint32_t preposeq, uint32_t flags, int *retval);
int _psynch_rw_longrdlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t * retval);
int _psynch_rw_rdlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_unlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_wrlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);
int _psynch_rw_yieldwrlock(proc_t p, user_addr_t rwlock, uint32_t lgenval, uint32_t ugenval, uint32_t rw_wc, int flags, uint32_t *retval);

void _pthread_find_owner(thread_t thread, struct stackshot_thread_waitinfo *waitinfo);
void * _pthread_get_thread_kwq(thread_t thread);

extern lck_grp_attr_t *pthread_lck_grp_attr;
extern lck_grp_t *pthread_lck_grp;
extern lck_attr_t *pthread_lck_attr;
extern lck_mtx_t *pthread_list_mlock;
extern thread_call_t psynch_thcall;

struct uthread* current_uthread(void);

int
workq_create_threadstack(proc_t p, vm_map_t vmap, mach_vm_offset_t *out_addr);

int
workq_destroy_threadstack(proc_t p, vm_map_t vmap, mach_vm_offset_t stackaddr);

void
workq_setup_thread(proc_t p, thread_t th, vm_map_t map, user_addr_t stackaddr,
		mach_port_name_t kport, int th_qos, int setup_flags, int upcall_flags);

int
workq_handle_stack_events(proc_t p, thread_t th, vm_map_t map,
		user_addr_t stackaddr, mach_port_name_t kport,
		user_addr_t events, int nevents, int upcall_flags);

void
workq_markfree_threadstack(proc_t p, thread_t th, vm_map_t vmap,
		user_addr_t stackaddr);

#endif // KERNEL

// magical `nkevents` values for _pthread_wqthread
#define WORKQ_EXIT_THREAD_NKEVENT   (-1)

#endif /* _SYS_PTHREAD_INTERNAL_H_ */

