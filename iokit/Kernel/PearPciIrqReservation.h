// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

// Synchronous boot-time PCI provider ABI: a rejected route has flags set
// to UINT32_MAX. No allocation or hardware access in this policy helper.
struct PearPciIrqRequest {
	uint32_t gsi, flags;
};
static_assert(sizeof(PearPciIrqRequest) == 8, "PCI IRQ reservation ABI");

// A GSI is a single physical line, regardless of the PCI segment. Reject
// the entire conflicting group rather than picking one firmware route and
// allowing another device on the same wire to retain a contradictory mode.
// The caller holds the global route lock and supplies controller eligibility.
static inline void
pear_pci_irq_validate_batch(PearPciIrqRequest *batch, bool *permitted, unsigned count)
{
	for (unsigned i = 0; i < count; ++i) {
		if (batch[i].flags > 7 || !(batch[i].flags & 1))
			permitted[i] = false;
	}
	for (unsigned i = 0; i < count; ++i) {
		for (unsigned j = i + 1; j < count; ++j) {
			if (batch[i].gsi != batch[j].gsi) continue;
			if (!permitted[i] || !permitted[j] ||
			    batch[i].flags != batch[j].flags || !(batch[i].flags & 4))
				permitted[i] = permitted[j] = false;
		}
	}
	// Invalidate every member even when a conflict was discovered late.
	for (unsigned i = 0; i < count; ++i) {
		if (permitted[i]) continue;
		for (unsigned j = 0; j < count; ++j)
			if (batch[i].gsi == batch[j].gsi) permitted[j] = false;
	}
	for (unsigned i = 0; i < count; ++i)
		if (!permitted[i]) batch[i].flags = UINT32_MAX;
}

// The platform route lock serializes this state machine. Keep old and new
// assignments separately: sharing and electrical flags must agree within
// each set, but a masked line can change mode across the transaction.
// Quarantined lines remain held until reboot, even if AML reported success.
enum class PearIrqOutcome : uint8_t { Committed, RolledBack, Quarantine };

class PearPciIrqHold {
	static constexpr unsigned limit = 256;
	PearPciIrqRequest before[limit] = {}, after[limit] = {};
	unsigned oldCount = 0, newCount = 0;
	enum class State : uint8_t { Idle, Held, Quarantined };
	State state = State::Idle;

	template<typename Eligible>
	static bool copyChecked(PearPciIrqRequest *dest, const PearPciIrqRequest *src,
	    unsigned count, Eligible eligible)
	{
		if (count > limit || (count && !src)) return false;
		bool permitted[limit] = {};
		for (unsigned i = 0; i < count; ++i) {
			dest[i] = src[i];
			permitted[i] = eligible(src[i].gsi);
		}
		pear_pci_irq_validate_batch(dest, permitted, count);
		for (unsigned i = 0; i < count; ++i)
			if (!permitted[i]) return false;
		return true;
	}

public:
	bool active() const { return state != State::Idle; }

	template<typename Eligible>
	bool begin(const PearPciIrqRequest *oldRoutes, unsigned oldSize,
	    const PearPciIrqRequest *newRoutes, unsigned newSize, Eligible eligible)
	{
		if (state != State::Idle ||
		    !copyChecked(before, oldRoutes, oldSize, eligible) ||
		    !copyChecked(after, newRoutes, newSize, eligible)) return false;
		oldCount = oldSize;
		newCount = newSize;
		state = State::Held;
		return true;
	}

	bool blocks(uint32_t gsi) const
	{
		if (state == State::Idle) return false;
		for (unsigned i = 0; i < oldCount; ++i)
			if (before[i].gsi == gsi) return true;
		for (unsigned i = 0; i < newCount; ++i)
			if (after[i].gsi == gsi) return true;
		return false;
	}

	// The caller checks hardware readback before supplying the outcome.
	// Publication is a non-failing update of the in-kernel reservation
	// table under routeLock, not a call into AML or an interrupt owner.
	template<typename Publish>
	bool finish(PearIrqOutcome outcome, Publish publish)
	{
		if (state != State::Held) return false;
		if (outcome == PearIrqOutcome::Quarantine) {
			state = State::Quarantined;
			return true;
		}
		if (outcome != PearIrqOutcome::Committed && outcome != PearIrqOutcome::RolledBack)
			return false;
		const auto *routes = outcome == PearIrqOutcome::Committed ? after : before;
		const auto count = outcome == PearIrqOutcome::Committed ? newCount : oldCount;
		publish(routes, count);
		oldCount = newCount = 0;
		state = State::Idle;
		return true;
	}
};
