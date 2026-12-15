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
#include <i386/mp.h>
#include <i386/acpi.h>
#include <i386/machine_routines.h>
#include <kern/cpu_number.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/processor.h>
#include <kern/thread.h>
#include <architecture/i386/pio.h>
#include <pexpert/pexpert.h>
// Private machine mapping API, used here by the in-kernel platform expert.
vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
}

#include "PearCPU.h"

extern "C" bool pear_vm_link_fixture(void);
extern "C" bool pear_vm_ich9_link_fixture(const void *, size_t);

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
constexpr unsigned vectorCount = sizeof(routes) / sizeof(routes[0]);
constexpr unsigned maxIoApics = 8;
constexpr unsigned maxShared = 8;
struct IoApic {
	volatile uint32_t *registers;
	uint32_t base, count, id, version;
	uint16_t requester;
	void *irUnit;
	uint8_t pciReservations[120]; // zero: not reserved; otherwise exact INTx flags
};
IoApic ioapics[maxIoApics];
unsigned ioapicCount;
struct IntxOwner {
	void *owner;
	volatile uint8_t *isr;
	pear_irq_filter_t filter;
	void *context;
	uint64_t sequence;
};
struct IntxLine {
	IoApic *controller;
	uint32_t gsi;
	uint8_t flags;
	uint8_t emptyInterrupts;
	IntxOwner clients[maxShared];
};
IntxLine intxLines[vectorCount];

// ABI shared with the PCI provider. ISR is a validated, retained, read-to-clear
// VirtIO ISR capability. No driver callbacks execute in interrupt context.
struct IntxRequest {
	uint32_t gsi;
	uint32_t flags;
	volatile uint8_t *isr;
};
// Generic filter ABI: a driver acknowledges only its own device and returns
// whether it claimed the interrupt. Lifetime is synchronized by routeLock.
struct FilterRequest {
	uint32_t gsi;
	uint32_t flags;
	pear_irq_filter_t filter;
	void *context;
};

uint32_t ioRead(IoApic *io, uint32_t reg)
{
	io->registers[0] = reg;
	return io->registers[4];
}
void ioWrite(IoApic *io, uint32_t reg, uint32_t value)
{
	io->registers[0] = reg;
	io->registers[4] = value;
}
uint32_t lineRegister(const IntxLine &line)
{
	return 0x10 + 2 * (line.gsi - line.controller->base);
}
void maskLine(IntxLine &line)
{
	uint32_t reg = lineRegister(line);
	ioWrite(line.controller, reg, ioRead(line.controller, reg) | (1U << 16));
}
void discoverIoApics()
{
	pear_ioapic_info info[maxIoApics] = {};
	unsigned count = acpi_get_ioapics(info, maxIoApics);
	for (unsigned i = 0; i < count; ++i) {
		auto *regs = reinterpret_cast<volatile uint32_t *>(ml_io_map(info[i].address, 4096));
		if (!regs) return;
		IoApic io = {regs, info[i].gsi_base, 0, info[i].id, 0, 0, nullptr, {}};
		uint32_t version = ioRead(&io, 1);
		io.count = ((version >> 16) & 0xff) + 1;
		io.version = version & 0xff;
		if (version == UINT32_MAX || io.count > 120 || io.base > UINT32_MAX - io.count) return;
		for (unsigned j = 0; j < i; ++j) {
			if (io.base < ioapics[j].base + ioapics[j].count &&
			    ioapics[j].base < io.base + io.count) return;
		}
		ioapics[i] = io;
	}
	ioapicCount = count;
	IOLog("PearPlatformExpert: %u IOAPIC controllers available\n", count);
}

#include "PearInterruptRemap.inc"
#include "PearPciIrqReservation.h"

static bool pciReservationsReady;
static PearPciIrqHold pciLinkHold;
static thread_t linkFixtureThread;
using PearIch9Pirq = bool (*)(uint8_t, bool, uint8_t *);
static PearIch9Pirq ich9Pirq;

static IoApic *controllerForGsi(uint32_t gsi)
{
	for (unsigned i = 0; i < ioapicCount; ++i)
		if (gsi >= ioapics[i].base && gsi - ioapics[i].base < ioapics[i].count)
			return &ioapics[i];
	return nullptr;
}

// Called with routeLock held; ACPI reserved-line policy is checked outside
// the lock by the caller. Never claim firmware/live IOAPIC sources.
static bool pciGsiQuiescent(uint32_t gsi)
{
	auto *io = controllerForGsi(gsi);
	if (!io) return false;
	uint32_t rte = ioRead(io, 0x10 + 2 * (gsi - io->base));
	if (!(rte & (1U << 16)) || (rte & ((1U << 12) | (1U << 14)))) return false;
	for (const auto &line : intxLines)
		if (line.controller && line.gsi == gsi) return false;
	return true;
}

static bool runLinkFixture(bool completePreflight, PearIch9Pirq pirq)
{
	unsigned enabled = 0;
	PE_parse_boot_argn("pear_aml_link_test", &enabled, sizeof(enabled));
	if (enabled != 1) return true;
	if (!completePreflight || !pirq) return false;
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (pciReservationsReady || linkFixtureThread || pciLinkHold.active()) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return false;
	}
	linkFixtureThread = current_thread();
	ich9Pirq = pirq;
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	// No AML or allocating Rust code under the route spinlock.
	bool ok = pear_vm_link_fixture();
	if (ok) {
		auto *chosen = IORegistryEntry::fromPath("IODeviceTree:/chosen");
		auto *tables = chosen ? OSDynamicCast(OSData, chosen->getProperty("pearOS,aml-tables")) : nullptr;
		ok = tables && pear_vm_ich9_link_fixture(tables->getBytesNoCopy(), tables->getLength());
		if (chosen) chosen->release();
	}
	state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (pciLinkHold.active()) {
		(void)pciLinkHold.finish(PearIrqOutcome::Quarantine,
		    [](const PearPciIrqRequest *, unsigned) {});
		ok = false;
	}
	ich9Pirq = nullptr;
	linkFixtureThread = nullptr;
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	return ok;
}

extern "C" bool pear_vm_verify_links(const uint8_t *, size_t, const uint8_t *, size_t,
    const PearPciIrqRequest *, uint8_t *, size_t);

// New loader snapshots let XNU independently verify each link assignment
// in an isolated read-only AML namespace. Legacy boots without a snapshot
// retain the existing immutable firmware routes, never _SRS authority.
static bool verifyPciLinks(const PearPciIrqRequest *batch, unsigned count, bool *permitted)
{
	IORegistryEntry *chosen = IORegistryEntry::fromPath("IODeviceTree:/chosen");
	if (!chosen) return false;
	auto *tables = OSDynamicCast(OSData, chosen->getProperty("pearOS,aml-tables"));
	auto *sources = OSDynamicCast(OSData, chosen->getProperty("pearOS,pci-intx-source"));
	bool ok = true;
	if (tables && sources) {
		uint8_t verified[256] = {};
		ok = sources->getLength() == count * 68 &&
		    pear_vm_verify_links((const uint8_t *)tables->getBytesNoCopy(), tables->getLength(),
		        (const uint8_t *)sources->getBytesNoCopy(), sources->getLength(),
		        batch, verified, count);
		for (unsigned i = 0; i < count; ++i)
			permitted[i] &= ok && verified[i] == 1;
	}
	chosen->release();
	return ok;
}

// One boot-lifetime reservation batch, before the PCI provider publishes any
// nubs. The policy is evaluated before acquiring the interrupt spinlock;
// controller state and conflicting allocations are checked under that lock.
static IOReturn reservePciRoutes(PearPciIrqRequest *batch, uintptr_t count, bool completePreflight,
    PearIch9Pirq pirq)
{
	if (!routeLock || !batch || !count || count > 256) return kIOReturnBadArgument;
	if (!runLinkFixture(completePreflight, pirq)) return kIOReturnUnsupported;
	bool permitted[256] = {};
	for (unsigned i = 0; i < count; ++i)
		permitted[i] = acpi_pci_gsi_allowed(batch[i].gsi) != 0;
	// No interpreter runs under routeLock. The provider has already
	// masked PCI sources; the final line-state check remains atomic.
	if (!verifyPciLinks(batch, (unsigned)count, permitted)) return kIOReturnUnsupported;
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (pciReservationsReady || linkFixtureThread || pciLinkHold.active()) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnBusy;
	}
	for (unsigned i = 0; i < count; ++i)
		if (!pciGsiQuiescent(batch[i].gsi)) permitted[i] = false;
	pear_pci_irq_validate_batch(batch, permitted, count);
	PearPciIrqRequest acceptedRoutes[256];
	unsigned accepted = 0;
	for (unsigned i = 0; i < count; ++i)
		if (batch[i].flags != UINT32_MAX) acceptedRoutes[accepted++] = batch[i];

	// The immutable boot route set is the first user of the transaction
	// boundary. No AML executes here; a future link update must hold
	// both verified old and proposed assignments across _SRS.
	if (!pciLinkHold.begin(nullptr, 0, acceptedRoutes, accepted,
	    [](uint32_t gsi) { return controllerForGsi(gsi) != nullptr; }) ||
	    !pciLinkHold.finish(PearIrqOutcome::Committed, [](const PearPciIrqRequest *routes, unsigned n) {
		    for (unsigned i = 0; i < n; ++i) {
			    auto *io = controllerForGsi(routes[i].gsi);
			    io->pciReservations[routes[i].gsi - io->base] = (uint8_t)routes[i].flags;
		    }
	    })) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnBusy;
	}
	pciReservationsReady = true;
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	IOLog("PearPlatformExpert: reserved %u/%u firmware PCI INTx routes before publication\n", accepted, (unsigned)count);
	return kIOReturnSuccess;
}

IOReturn intxOperation(const char *name, void *owner, void *vectorArg,
    void *requestArg, void *sequenceArg)
{
	if (!routeLock || !owner || !vectorArg) return kIOReturnBadArgument;
	const bool isa = !strcmp(name, "PearAllocateISA");
	const bool sci = !strcmp(name, "PearAllocateSCI");
	const bool generic = isa || sci || !strcmp(name, "PearAllocateFilterINTx");
	const bool allocate = generic || !strcmp(name, "PearAllocateINTx");
	const bool release = !strcmp(name, "PearReleaseINTx");
	auto *vector = static_cast<uint32_t *>(vectorArg);
	auto *sequence = static_cast<uint64_t *>(sequenceArg);
	IntxRequest normalized = {};
	pear_irq_filter_t filter = nullptr;
	void *context = nullptr;
	if (allocate && requestArg) {
		if (generic) {
			auto *req = static_cast<FilterRequest *>(requestArg);
			normalized.gsi = req->gsi;
			normalized.flags = req->flags;
			filter = req->filter;
			context = req->context;
		} else normalized = *static_cast<IntxRequest *>(requestArg);
	}
	auto *request = &normalized;
	if (!release && !sequence) return kIOReturnBadArgument;
	if (allocate && (!requestArg || (!request->isr && !filter) ||
	    (request->flags & ~7U) || (!isa && !sci && (!(request->flags & 1) ||
	    !acpi_pci_gsi_allowed(request->gsi)))))
		return kIOReturnUnsupported;
	if (allocate) reapIrVectors();
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (allocate) {
		unsigned apic = cpu_to_lapic[boot_cpu_id];
		unsigned index = vectorCount;
		IoApic *controller = controllerForGsi(request->gsi);
		bool existing = false;
		if (controller) {
			uint8_t reservation = controller->pciReservations[request->gsi - controller->base];
			if (pciLinkHold.blocks(request->gsi) ||
			    ((isa || sci) ? reservation != 0 :
			    (!pciReservationsReady || reservation != request->flags))) {
				IOSimpleLockUnlockEnableInterrupt(routeLock, state);
				return kIOReturnUnsupported;
			}
		}
		if (controller && apic < 255 && lapic_interrupt_base == LAPIC_DEFAULT_INTERRUPT_BASE) {
			for (unsigned i = 0; i < vectorCount; ++i) {
				if (intxLines[i].controller && intxLines[i].gsi == request->gsi) {
					index = i;
					existing = true;
					break;
				}
				if (index == vectorCount && !routes[i].owner && !intxLines[i].controller && !retiredVectors[i])
					index = i;
			}
		}
		if (index < vectorCount) {
			auto &line = intxLines[index];
			if ((!existing || (line.flags == request->flags && (line.flags & 4))) &&
			    (!existing || line.emptyInterrupts < 32)) {
				for (auto &client : line.clients) {
					if (client.owner) continue;
					if (!existing) {
						line.controller = controller;
						line.gsi = request->gsi;
						line.flags = (uint8_t)request->flags;
						line.emptyInterrupts = 0;
						uint32_t reg = lineRegister(line);
						// Never take over an already enabled firmware route.
						if (!(ioRead(controller, reg) & (1U << 16))) {
							line.controller = nullptr;
							break;
						}
						uint32_t lo = (1U << 16) | ((request->flags & 1) ? (1U << 15) : 0) |
						    ((request->flags & 2) ? (1U << 13) : 0) | (firstVector + index);
						uint32_t hi = apic << 24;
						if (pearIr) {
							uint8_t vector = firstVector + index;
							uint8_t handle;
							if (!allocateIr(static_cast<IrDomain *>(controller->irUnit), vector, apic, controller->requester, &handle)) {
								line.controller = nullptr;
								break;
							}
							pear_ir_ioapic(handle, (uint8_t)(line.gsi - controller->base), request->flags, &lo, &hi);
						}
						ioWrite(controller, reg + 1, hi);
						ioWrite(controller, reg, lo);
					}
					client.owner = owner;
					client.isr = request->isr;
					client.filter = filter;
					client.context = context;
					*sequence = client.sequence;
					*vector = firstVector + index;
					uint32_t reg = lineRegister(line);
					ioWrite(controller, reg, ioRead(controller, reg) & ~(1U << 16));
					IOSimpleLockUnlockEnableInterrupt(routeLock, state);
					return kIOReturnSuccess;
				}
			}
		}
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnNoResources;
	}
	unsigned index = *vector - firstVector;
	if (index >= vectorCount || !intxLines[index].controller) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnNotOpen;
	}
	auto &line = intxLines[index];
	IntxOwner *client = nullptr;
	for (auto &candidate : line.clients) {
		if (candidate.owner == owner) { client = &candidate; break; }
	}
	if (!client) {
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnNotOpen;
	}
	if (release) {
		client->owner = nullptr;
		client->isr = nullptr;
		client->filter = nullptr;
		client->context = nullptr;
		bool occupied = false;
		for (auto &candidate : line.clients) occupied |= candidate.owner != nullptr;
		if (!occupied) {
			maskLine(line);
			if (pearIr) {
				// Drain the masked source into the LAPIC; the next allocation
				// can reap its vector after checking IRR and ISR.
				if (line.flags & 1) line.controller->registers[0x40 / 4] = line.gsi - line.controller->base;
				retireIr(index);
			}
			line.controller = nullptr;
		}
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		thread_wakeup((event_t)client);
		return kIOReturnSuccess;
	}
	uint64_t deadline;
	clock_interval_to_deadline(5, NSEC_PER_SEC, &deadline);
	while (client->owner == owner && *sequence == client->sequence && line.emptyInterrupts < 32) {
		wait_result_t result = assert_wait_deadline((event_t)client, THREAD_UNINT, deadline);
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		if (result == THREAD_WAITING) result = thread_block(THREAD_CONTINUE_NULL);
		if (result != THREAD_AWAKENED) return kIOReturnTimeout;
		state = IOSimpleLockLockDisableInterrupt(routeLock);
	}
	bool delivered = client->owner == owner && *sequence != client->sequence;
	if (delivered) *sequence = client->sequence;
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	return delivered ? kIOReturnSuccess : kIOReturnAborted;
}

} // namespace

extern "C" bool
pear_aml_ich9_pirq(uint8_t reg, bool write, uint8_t *value)
{
	// The callback is temporary and only the synchronous boot fixture owns it.
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	const bool held = linkFixtureThread == current_thread() && pciLinkHold.active() &&
	    !pciReservationsReady && (reg == 0x68 || reg == 0x69);
	auto callback = held ? ich9Pirq : nullptr;
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	if (!callback || !value) return false;
	if (!write) return callback(reg, false, value);
	uint8_t old;
	if (!callback(reg, false, &old)) return false;
	if (old == *value) return true;
	// PIRQ writes affect the legacy PIC independently of the held APIC
	// inputs. Refuse to move either an unmasked old or new PIC input.
	const uint16_t mask = inb(0x21) | (inb(0xa1) << 8);
	auto masked = [mask](uint8_t pirq) { return (pirq & 0x80) || (mask & (1U << (pirq & 15))); };
	if (!masked(old) || !masked(*value)) {
		IOLog("PearAML: ICH9 PIRQ write denied: PIC mask 0x%x, route 0x%x -> 0x%x\n", mask, old, *value);
		return false;
	}
	return callback(reg, true, value);
}

// The boot link fixtures borrow the old/new IOAPIC union while Rust
// executes _SRS. Neither synthetic links nor ICH9 PIC links are eligible
// for publication in the APIC routing table.
extern "C" bool
pear_irq_link_begin(const PearPciIrqRequest *before, size_t oldCount,
    const PearPciIrqRequest *after, size_t newCount)
{
	if (!routeLock || !before || !after || !oldCount || !newCount ||
	    oldCount > 64 || newCount > 64) return false;
	for (size_t i = 0; i < oldCount; ++i)
		if (!acpi_pci_gsi_allowed(before[i].gsi)) return false;
	for (size_t i = 0; i < newCount; ++i)
		if (!acpi_pci_gsi_allowed(after[i].gsi)) return false;
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	bool ok = linkFixtureThread == current_thread() && !pciReservationsReady &&
	    pciLinkHold.begin(before, (unsigned)oldCount, after, (unsigned)newCount, pciGsiQuiescent);
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	return ok;
}

extern "C" bool
pear_irq_link_finish(uint32_t outcome)
{
	if (!routeLock || outcome > 2) return false;
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	// Reserve the independently verified APIC assignments in the caller.
	bool ok = linkFixtureThread == current_thread() && !pciReservationsReady &&
	    pciLinkHold.finish(static_cast<PearIrqOutcome>(outcome),
	        [](const PearPciIrqRequest *, unsigned) {});
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
	if (ok) IOLog("PearPlatformExpert: link fixture hold %s\n",
	    outcome == 0 ? "committed" : outcome == 1 ? "rolled back" : "quarantined");
	return ok;
}

#include "PearAmlRuntime.inc"

namespace {
struct GpeByte {
	uint16_t status, enable;
	uint8_t base, owned, edge, pending;
};

struct FixedSci {
	pear_sci_info info;
	uint32_t vector;
	uint64_t sequence;
	uint32_t pending;
	bool aml, ec;
	unsigned byteCount;
	GpeByte bytes[256 / 8]; // Validated, disjoint ACPI GPE number ranges.
};
FixedSci fixedSci;
constexpr uint16_t powerButton = 1U << 8;

bool fixedSciFilter(void *context)
{
	auto *sci = static_cast<FixedSci *>(context);
	bool claimed = false;
	for (uint16_t port : sci->info.event) {
		if (!port) continue;
		if ((inw(port) & inw(port + 2)) & powerButton) {
			outw(port, powerButton); // PM1_STS is write-one-to-clear
			claimed = true;
		}
	}
	if (claimed) __atomic_add_fetch(&sci->pending, 1, __ATOMIC_RELEASE);
	// externalInterrupt holds routeLock across the filter. Mask before
	// acknowledging edges so another edge can latch while AML runs.
	for (unsigned i = 0; i < sci->byteCount; ++i) {
		auto &reg = sci->bytes[i];
		uint8_t enabled = inb(reg.enable);
		uint8_t active = inb(reg.status) & enabled & reg.owned;
		if (!active) continue;
		outb(reg.enable, enabled & ~active);
		if (active & reg.edge) outb(reg.status, active & reg.edge);
		__atomic_fetch_or(&reg.pending, active, __ATOMIC_RELEASE);
		claimed = true;
	}
	return claimed;
}

void startGpes(FixedSci &sci)
{
	unsigned count = 0;
	for (unsigned block = 0; block < 2; ++block) {
		unsigned size = sci.info.gpe_length[block] / 2;
		for (unsigned j = 0; j < size; ++j) {
			GpeByte reg = {};
			reg.status = sci.info.gpe[block] + j;
			reg.enable = reg.status + size;
			reg.base = sci.info.gpe_base[block] + j * 8;
			for (unsigned bit = 0; bit < 8; ++bit) {
				int trigger = pear_aml_trigger(reg.base + bit);
				if (trigger != 1 && trigger != 2) continue;
				reg.owned |= 1U << bit;
				if (trigger == 2) reg.edge |= 1U << bit;
			}
			if (reg.owned) sci.bytes[count++] = reg;
		}
	}
	// Publish complete descriptors before unmasking. Preserve latched
	// hotplug requests that arrived during namespace initialization.
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	sci.byteCount = count;
	for (unsigned i = 0; i < count; ++i) {
		auto &reg = sci.bytes[i];
		outb(reg.enable, inb(reg.enable) | reg.owned);
	}
	IOSimpleLockUnlockEnableInterrupt(routeLock, state);
}

void serviceGpes(FixedSci &sci)
{
	for (unsigned i = 0; i < sci.byteCount; ++i) {
		auto &reg = sci.bytes[i];
		uint8_t pending = __atomic_exchange_n(&reg.pending, 0, __ATOMIC_ACQ_REL);
		for (unsigned bit = 0; bit < 8; ++bit) {
			uint8_t mask = 1U << bit;
			if (!(pending & mask)) continue;
			unsigned number = reg.base + bit;
			int error = pear_aml_gpe(number);
			if (error) {
				IOLog("PearACPI: GPE %02x failed (%d), left masked\n", number, error);
				continue;
			}
			// Serialize enable-byte updates with sibling events in the ISR.
			auto state = IOSimpleLockLockDisableInterrupt(routeLock);
			if (!(reg.edge & mask)) outb(reg.status, mask);
			outb(reg.enable, inb(reg.enable) | mask);
			IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		}
	}
}

void fixedSciWorker(void *context, wait_result_t)
{
	auto *sci = static_cast<FixedSci *>(context);
	bool runtime = sci->aml && pear_aml_start(sci->ec);
	bool started = false;
	for (;;) {
		// Keep latched hotplug bits pending until PCI can resolve bridge
		// paths and publish nubs. Fixed events remain live during startup.
		if (runtime && !started && __atomic_load_n(&pciEvent, __ATOMIC_ACQUIRE)) {
			startGpes(*sci);
			started = true;
			IOLog("PearAML: runtime ready, %u active GPE bytes\n", sci->byteCount);
		}
		IOReturn result = intxOperation("PearWaitINTx", sci, &sci->vector, nullptr, &sci->sequence);
		uint32_t count = __atomic_exchange_n(&sci->pending, 0, __ATOMIC_ACQ_REL);
		if (count) IOLog("PearACPI: fixed SCI power-button event (%u)\n", count);
		if (result == kIOReturnSuccess || result == kIOReturnTimeout) {
			serviceGpes(*sci);
			continue;
		}
		// The route may have been masked by the storm guard. Stop only our
		// event and relinquish the route; never disturb other firmware bits.
		auto state = IOSimpleLockLockDisableInterrupt(routeLock);
		for (unsigned i = 0; i < sci->byteCount; ++i) {
			auto &reg = sci->bytes[i];
			outb(reg.enable, inb(reg.enable) & ~reg.owned);
		}
		for (uint16_t port : sci->info.event)
			if (port) outw(port + 2, inw(port + 2) & ~powerButton);
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		(void)intxOperation("PearReleaseINTx", sci, &sci->vector, nullptr, nullptr);
		IOLog("PearACPI: SCI service stopped\n");
		break;
	}
	thread_terminate(current_thread());
}

void startFixedSci()
{
	unsigned enabled = 0, aml = 0, ec = 0;
	PE_parse_boot_argn("pear_fixed_sci", &enabled, sizeof(enabled));
	PE_parse_boot_argn("pear_aml_runtime", &aml, sizeof(aml));
	PE_parse_boot_argn("pear_acpi_ec", &ec, sizeof(ec));
	if (!enabled && aml != 1) return;
	auto &sci = fixedSci;
	sci.aml = aml == 1;
	if (!acpi_get_fixed_sci(&sci.info)) {
		IOLog("PearACPI: unsupported fixed SCI registers\n");
		return;
	}
	// EC ports must not alias fixed ACPI register blocks. Only the
	// explicit experimental boot mode may request the conventional pair.
	sci.ec = sci.aml && ec == 1;
	for (unsigned i = 0; i < 2 && sci.ec; ++i) {
		for (unsigned port = 0x62; port <= 0x66; port += 4) {
			if ((sci.info.event[i] && port >= sci.info.event[i] && port < sci.info.event[i] + 4U) ||
			    (sci.info.control[i] && port >= sci.info.control[i] && port < sci.info.control[i] + 2U) ||
			    (sci.info.gpe[i] && port >= sci.info.gpe[i] && port < sci.info.gpe[i] + sci.info.gpe_length[i]) ||
			    port == sci.info.smi_command) sci.ec = false;
		}
		unsigned first = sci.info.gpe_base[i];
		unsigned count = (sci.info.gpe_length[i] / 2U) * 8U;
		for (unsigned n = first; n < first + count && n < 256; ++n)
			ecGpeMask[n / 8] |= 1U << (n % 8);
	}
	// Preserve any pre-existing firmware event ownership.
	for (unsigned i = 0; i < 2; ++i) {
		uint16_t port = sci.info.event[i];
		if (port && (inw(port + 2) & ~powerButton)) return;
		for (unsigned j = sci.info.gpe_length[i] / 2; j < sci.info.gpe_length[i]; ++j)
			if (inb(sci.info.gpe[i] + j)) return;
	}
	if (!(inw(sci.info.control[0]) & 1)) {
		if (!sci.info.smi_command || !sci.info.enable_command) return;
		outb(sci.info.smi_command, sci.info.enable_command);
		for (unsigned i = 0; i < 100 && !(inw(sci.info.control[0]) & 1); ++i)
			IOSleep(1);
		if (!(inw(sci.info.control[0]) & 1)) return;
	}
	// Mask and clear only the power-button event before installing the route.
	for (uint16_t port : sci.info.event) {
		if (!port) continue;
		outw(port + 2, inw(port + 2) & ~powerButton);
		outw(port, powerButton);
	}
	FilterRequest request = {sci.info.gsi, sci.info.flags, fixedSciFilter, &sci};
	if (intxOperation("PearAllocateSCI", &sci, &sci.vector, &request, &sci.sequence) != kIOReturnSuccess) {
		IOLog("PearACPI: SCI route unavailable\n");
		return;
	}
	thread_t thread;
	if (kernel_thread_start(fixedSciWorker, &sci, &thread) != KERN_SUCCESS) {
		(void)intxOperation("PearReleaseINTx", &sci, &sci.vector, nullptr, nullptr);
		return;
	}
	thread_deallocate(thread);
	for (uint16_t port : sci.info.event)
		if (port) outw(port + 2, inw(port + 2) | powerButton);
	IOLog("PearACPI: fixed SCI ready GSI=%u vector=0x%x\n", sci.info.gsi, sci.vector);
}

// The trap path encodes the CPU above the vector byte. Keep interrupt context
// independent of kext lifetimes: only touch permanent platform event storage.
void externalInterrupt(void *, void *, void *, int source)
{
	bool eoiDone = false;
	unsigned index = (source & 0xffU) - firstVector;
	if (index < sizeof(routes) / sizeof(routes[0])) {
		Route *route = &routes[index];
		IOSimpleLockLock(routeLock);
		bool active = route->owner != nullptr;
		IntxOwner *wake[maxShared] = {};
		unsigned count = 0;
		if (active) {
			++route->sequence;
		} else if (intxLines[index].controller) {
			auto &line = intxLines[index];
			for (auto &client : line.clients) {
				if (client.owner && (client.filter ? client.filter(client.context) :
				    (client.isr && (*client.isr & 3)))) {
					++client.sequence;
					wake[count++] = &client;
				}
			}
			// A device not owned by this driver must not livelock the CPU.
			if (count) line.emptyInterrupts = 0;
			else if (++line.emptyInterrupts >= 32) {
				maskLine(line);
				for (auto &client : line.clients)
					if (client.owner) wake[count++] = &client;
			}
		}
		// With an edge IRTE the local APIC cannot broadcast a level EOI.
		// The IOAPIC's directed EOI uses the remapped RTE's virtual vector.
		if (pearIr && intxLines[index].controller && (intxLines[index].flags & 1)) {
			auto &line = intxLines[index];
			lapic_end_of_interrupt();
			line.controller->registers[0x40 / 4] = line.gsi - line.controller->base;
			eoiDone = true;
		}
		IOSimpleLockUnlock(routeLock);
		if (active) thread_wakeup((event_t)route);
		for (unsigned i = 0; i < count; ++i) thread_wakeup((event_t)wake[i]);
	}
	if (!eoiDone) lapic_end_of_interrupt();
}
}

extern "C" bool
pear_register_isa_irq(uint8_t irq, pear_irq_filter_t filter, void *context, uint32_t *vector)
{
	if (!filter || !context || !vector) return false;
	FilterRequest req = {};
	if (!acpi_isa_irq_route(irq, &req.gsi, &req.flags)) return false;
	req.filter = filter;
	req.context = context;
	uint64_t sequence = 0;
	return intxOperation("PearAllocateISA", context, vector, &req, &sequence) == kIOReturnSuccess;
}

extern "C" void
pear_release_isa_irq(void *context, uint32_t vector)
{
	(void)intxOperation("PearReleaseINTx", context, &vector, nullptr, nullptr);
}

IOReturn
PearPlatformExpert::callPlatformFunction(const char *name, bool wait, void *owner,
    void *vectorArg, void *addressArg, void *sequenceArg)
{
	if (name && !strcmp(name, "PearReservePCIRoutes")) {
		return reservePciRoutes(static_cast<PearPciIrqRequest *>(owner), (uintptr_t)vectorArg,
		    (uintptr_t)addressArg == 1, reinterpret_cast<PearIch9Pirq>(sequenceArg));
	}
	if (name && !strcmp(name, "PearRegisterPCIHotplug")) {
		if (!owner || !vectorArg) return kIOReturnBadArgument;
		// Only the non-unloadable boot PCI provider registers these callbacks.
		// Publish the complete pair while holding the route lock, then allow
		// the SCI worker to acquire the immutable callbacks without it.
		auto state = IOSimpleLockLockDisableInterrupt(routeLock);
		if (__atomic_load_n(&pciEvent, __ATOMIC_RELAXED)) {
			IOSimpleLockUnlockEnableInterrupt(routeLock, state);
			return kIOReturnBusy;
		}
		pciConfigRead = reinterpret_cast<PearPciConfigRead>(vectorArg);
		__atomic_store_n(&pciEvent, reinterpret_cast<PearPciEvent>(owner), __ATOMIC_RELEASE);
		IOSimpleLockUnlockEnableInterrupt(routeLock, state);
		return kIOReturnSuccess;
	}
	if (name && (!strcmp(name, "PearAllocateINTx") || !strcmp(name, "PearAllocateFilterINTx") ||
	    !strcmp(name, "PearReleaseINTx") || !strcmp(name, "PearWaitINTx")))
		return intxOperation(name, owner, vectorArg, addressArg, sequenceArg);
	const bool message = name && !strcmp(name, "PearAllocateMSIMessageV2");
	const bool allocate = message || (name && !strcmp(name, "PearAllocateMSI"));
	const bool release = name && !strcmp(name, "PearReleaseMSI");
	if (!allocate && !release && (!name || strcmp(name, "PearWaitMSI"))) {
		return IOService::callPlatformFunction(name, wait, owner, vectorArg, addressArg, sequenceArg);
	}
	if (!routeLock || !owner || !vectorArg || (!release && !sequenceArg)) {
		return kIOReturnBadArgument;
	}
	auto *vector = static_cast<uint32_t *>(vectorArg);
	auto *sequence = static_cast<uint64_t *>(sequenceArg);
	if (allocate) reapIrVectors();
	auto state = IOSimpleLockLockDisableInterrupt(routeLock);
	if (allocate) {
		unsigned apic = cpu_to_lapic[boot_cpu_id];
		auto *req = message ? static_cast<MsiMessage *>(addressArg) : nullptr;
		// Require an exact requester (including validated PCIe paths) and
		// coverage by the firmware's remapping domain.
		auto *unit = pearIr ? irSelect(req) : nullptr;
		bool sourceOk = !pearIr || unit;
		if (addressArg && sourceOk && apic < 255 && lapic_interrupt_base == LAPIC_DEFAULT_INTERRUPT_BASE) {
			for (unsigned i = 0; i < vectorCount; ++i) {
				auto &route = routes[i];
				if (!route.owner && !intxLines[i].controller && !retiredVectors[i]) {
					uint32_t addr = 0xfee00000U | (apic << 12), data = firstVector + i;
					*vector = firstVector + i;
					if (pearIr) {
						uint8_t handle;
						if (!allocateIr(unit, (uint8_t)*vector, apic, (uint16_t)req->requester, &handle)) break;
						pear_ir_msi(handle, &addr, &data);
					}
					route.owner = owner;
					*sequence = route.sequence;
					if (req) { req->address = addr; req->data = data; }
					else *static_cast<uint32_t *>(addressArg) = addr;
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
		if (pearIr) retireIr(index);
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
	discoverIoApics();
	startVtd();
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
	startFixedSci();

	return true;
}
