// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

// Release proof passed as addressArg to PearReleaseMSI/PearReleaseINTx only
// after the PCI provider stopped every producer, disabled bus mastering and
// masked MSI/MSI-X/INTx with config readback. It authorizes recycling the
// retired IRTE index; a release without it leaves the index permanently dead.
#define PEAR_PCI_QUIESCE_PROOF ((void *)0x5043495155494553ULL)

// Synchronous boot-time PCI provider ABI: a rejected route has flags set
// to UINT32_MAX. No allocation or hardware access in this policy helper.
struct PearPciIrqRequest {
	uint32_t gsi, flags;
};
static_assert(sizeof(PearPciIrqRequest) == 8, "PCI IRQ reservation ABI");

static inline void
pear_pci_irq_validate_batch(PearPciIrqRequest *batch, bool *permitted, unsigned count);

// Each route's 68-byte source is the canonical AML path and little-endian
// resource index from the loader. A change covers all users of that identity.
struct PearPciLinkChange {
	uint8_t source[68];
	PearPciIrqRequest before, after;
};

// Synchronous pre-publication platform call "PearUpdatePCILinks": owner
// points to this request; the other three arguments must be null. The scanner
// keeps all PCI sources masked until the call returns, including on failure.
// Only success replaces routes with the committed complete batch.
struct PearPciLinkUpdate {
	PearPciIrqRequest *routes;
	uint32_t count;
	const PearPciLinkChange *changes;
	uint32_t changeCount;
	bool completePreflight;
	bool (*rcba)(uint64_t address, bool write, uint16_t *value);
};

static inline bool
pear_pci_irq_stage_links(const PearPciIrqRequest *routes, const uint8_t *sources,
    unsigned count, const PearPciLinkChange *changes, unsigned changeCount,
    PearPciIrqRequest *staged)
{
	if (!routes || !sources || !changes || !staged || !count || count > 256 ||
	    !changeCount || changeCount > 64 || routes == staged) return false;
	bool used[64] = {};
	for (unsigned i = 0; i < changeCount; ++i) {
		const auto &change = changes[i];
		// Fixed GSIs have no link to program. Both assignments must be
		// level-triggered and use only defined electrical flag bits.
		if (change.source[0] != '\\' || change.before.flags > 7 ||
		    !(change.before.flags & 1) || change.after.flags > 7 ||
		    !(change.after.flags & 1)) return false;
		for (unsigned j = 0; j < i; ++j)
			if (!__builtin_memcmp(change.source, changes[j].source, 68)) return false;
	}
	for (unsigned i = 0; i < count; ++i) {
		staged[i] = routes[i];
		const uint8_t *identity = sources + i * 68;
		for (unsigned j = 0; j < changeCount; ++j) {
			const auto &change = changes[j];
			if (__builtin_memcmp(identity, change.source, 68)) continue;
			if (routes[i].gsi != change.before.gsi || routes[i].flags != change.before.flags)
				return false;
			staged[i] = change.after;
			used[j] = true;
			break;
		}
	}
	for (unsigned j = 0; j < changeCount; ++j)
		if (!used[j]) return false;
	// Evaluate the whole proposed routing set, including unchanged links,
	// before a hold or any chipset write can be attempted.
	bool permitted[256] = {};
	for (unsigned i = 0; i < count; ++i) permitted[i] = true;
	pear_pci_irq_validate_batch(staged, permitted, count);
	for (unsigned i = 0; i < count; ++i)
		if (!permitted[i]) return false;
	return true;
}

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
	// Quarantine blocks allocation, but must not grant hardware write
	// authority: the previous transaction no longer has a verified owner.
	bool held() const { return state == State::Held; }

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

	// Build and reserve the exact full batch together while the caller holds
	// routeLock. The output is scratch until finish(Committed); on failure
	// neither this hold nor the caller's original routes are changed.
	template<typename Eligible>
	bool beginLinks(const PearPciIrqRequest *routes, const uint8_t *sources,
	    unsigned count, const PearPciLinkChange *changes, unsigned changeCount,
	    PearPciIrqRequest *staged, Eligible eligible)
	{
		if (state != State::Idle ||
		    !pear_pci_irq_stage_links(routes, sources, count, changes, changeCount, staged))
			return false;
		return begin(routes, count, staged, count, eligible);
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
