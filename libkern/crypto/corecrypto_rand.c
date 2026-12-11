/*
 * Copyright (c) 2016 Apple Computer, Inc. All rights reserved.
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

#include <libkern/crypto/crypto_internal.h>
#include <corecrypto/ccrng.h>
#include <libkern/crypto/rand.h>
#include <string.h>

/*
 * pearOS: a bare mach_kernel has no corecrypto kext, and only that kext
 * calls register_crypto_functions(). Without the fallbacks below the first
 * user (vm_map_store) dereferences a NULL g_crypto_funcs and panics.
 *
 * The fallbacks use randomness the kernel already has:
 *
 *  - cc_rand_generate() draws from the kernel's early HMAC-SHA256 DRBG,
 *    the same source read_erandom() uses before the corecrypto kext
 *    installs the kernel PRNG. This is cryptographically strong.
 *  - the kmem generator is a lock-free xoshiro256** seeded from that
 *    DRBG. kmem documents that its generator need not be cryptographic
 *    and must not take locks.
 *
 * Every function still prefers g_crypto_funcs when a real corecrypto
 * implementation is registered, so kernel collections keep the original
 * behaviour.
 */

extern uint64_t early_random(void);

struct pear_kmem_rng {
	uint64_t state[4];
};

static inline uint64_t
pear_rotl64(uint64_t value, unsigned int count)
{
	return (value << count) | (value >> (64 - count));
}

static inline uint64_t
pear_splitmix64(uint64_t *seed)
{
	uint64_t z = (*seed += 0x9e3779b97f4a7c15ULL);

	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
	return z ^ (z >> 31);
}

static inline uint64_t
pear_xoshiro256ss(struct pear_kmem_rng *rng)
{
	uint64_t *s = rng->state;
	uint64_t result = pear_rotl64(s[1] * 5, 7) * 9;
	uint64_t t = s[1] << 17;

	s[2] ^= s[0];
	s[3] ^= s[1];
	s[1] ^= s[2];
	s[0] ^= s[3];
	s[2] ^= t;
	s[3] = pear_rotl64(s[3], 45);

	return result;
}

static void
pear_kmem_rng_seed(struct pear_kmem_rng *rng)
{
	uint64_t seed = early_random();
	bool all_zero = true;

	for (size_t i = 0; i < sizeof(rng->state) / sizeof(rng->state[0]); i++) {
		rng->state[i] = pear_splitmix64(&seed);
		all_zero &= (rng->state[i] == 0);
	}
	if (all_zero) {
		/* xoshiro256** cannot leave the all-zero state. */
		rng->state[0] = 1;
	}
}

int
cc_rand_generate(void *out, size_t outlen)
{
	struct ccrng_state *rng_state = NULL;
	int error = -1;
	uint8_t *cursor = out;

	if (g_crypto_funcs) {
		rng_state = g_crypto_funcs->ccrng_fn(&error);
		if (rng_state != NULL) {
			error = ccrng_generate(rng_state, outlen, out);
		}
		return error;
	}

	while (outlen > 0) {
		uint64_t draw = early_random();
		size_t chunk = outlen < sizeof(draw) ? outlen : sizeof(draw);

		memcpy(cursor, &draw, chunk);
		cursor += chunk;
		outlen -= chunk;
	}

	return 0;
}

int
random_buf(void *buf, size_t buflen)
{
	return cc_rand_generate(buf, buflen);
}

void
crypto_random_generate(
	crypto_random_ctx_t ctx,
	void *random,
	size_t random_size)
{
	uint8_t *cursor = random;

	if (g_crypto_funcs) {
		g_crypto_funcs->random_generate_fn(ctx, random, random_size);
		return;
	}

	while (random_size > 0) {
		uint64_t draw = pear_xoshiro256ss(ctx);
		size_t chunk = random_size < sizeof(draw) ? random_size : sizeof(draw);

		memcpy(cursor, &draw, chunk);
		cursor += chunk;
		random_size -= chunk;
	}
}

void
crypto_random_uniform(
	crypto_random_ctx_t ctx,
	uint64_t bound,
	uint64_t *random)
{
	uint64_t threshold;
	uint64_t draw;

	if (g_crypto_funcs) {
		g_crypto_funcs->random_uniform_fn(ctx, bound, random);
		return;
	}

	if (bound <= 1) {
		*random = 0;
		return;
	}

	/* Rejection sampling keeps the result unbiased. */
	threshold = (uint64_t)(-bound) % bound;
	do {
		draw = pear_xoshiro256ss(ctx);
	} while (draw < threshold);

	*random = draw % bound;
}

size_t
crypto_random_kmem_ctx_size(void)
{
	if (g_crypto_funcs) {
		return g_crypto_funcs->random_kmem_ctx_size_fn();
	}
	return sizeof(struct pear_kmem_rng);
}

void
crypto_random_kmem_init(
	crypto_random_ctx_t ctx)
{
	if (g_crypto_funcs) {
		g_crypto_funcs->random_kmem_init_fn(ctx);
		return;
	}
	pear_kmem_rng_seed(ctx);
}
