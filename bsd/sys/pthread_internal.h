/*
 * Copyright (c) 2000-2003 Apple Computer, Inc. All rights reserved.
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

#ifndef _SYS_PTHREAD_INTERNAL_H_
#define _SYS_PTHREAD_INTERNAL_H_

#include <sys/user.h>
#include <kern/thread_call.h>

struct ksyn_waitq_element {
#if __LP64__
	/*
	 * The pthread provider owns this structure (Apple's libpthread
	 * kern/synch_internal.h); XNU only reserves space for it inside
	 * struct uthread. The reserve must match the provider exactly or the
	 * provider writes past the uthread.
	 *
	 * Provider layout on LP64: TAILQ link (16) + queue pointer (8) +
	 * thread (8) + state/flags (4) + lockseq (4) + count (4) +
	 * psynchretval (4) + uthread pointer (8) = 56 bytes, align 8, with
	 * kwe_uth at offset 48. Libpthread-539.100.4 asserts this itself.
	 */
	char opaque[56];
#else
	char opaque[32];
#endif
};

void workq_mark_exiting(struct proc *);
void workq_exit(struct proc *);
void pthread_init(void);

#endif /* _SYS_PTHREAD_INTERNAL_H_ */
