// SPDX-License-Identifier: MIT
// Included by the x86 platform expert after IOAPIC discovery. The Rust
// controller owns register sequencing and queued IEC invalidation.
extern "C" {
void *pear_ir_start(void *, void *, uint64_t, void *, uint64_t, void *, uint64_t, uint8_t);
bool pear_ir_program(void *, uint8_t, uint8_t, uint8_t, uint16_t, bool);
void pear_ir_msi(uint8_t, uint32_t *, uint32_t *);
void pear_ir_ioapic(uint8_t, uint8_t, uint32_t, uint32_t *, uint32_t *);
}
struct MsiMessage {
	uint32_t segment, requester, address, data;
	const uint16_t *ancestors;
};
constexpr unsigned maxIrDomains = 8;
struct IrDomain {
	uint64_t base;
	uint16_t segment;
	bool includeAll;
	unsigned count, nextIndex;
	uint8_t scopes[255][4];
	void *unit;
};
static IrDomain irDomains[maxIrDomains];
static unsigned irDomainCount;
static bool pearIr;
static IrDomain *irRouteUnits[vectorCount];
static uint8_t irRouteIndex[vectorCount];
// Independent entry indices are never recycled: a stale PCI message to a
// retired handle cannot hit a different route. IEC drain plus a target CPU
// IRR/ISR check permits recycling the LAPIC vector itself.
static bool retiredVectors[vectorCount];

static IrDomain *irSelect(const MsiMessage *req)
{
	if (!req || !req->ancestors || req->segment > 0xffff || req->requester > 0xffff) return nullptr;
	IrDomain *explicitUnit = nullptr, *fallback = nullptr;
	unsigned best = 0;
	for (unsigned i = 0; i < irDomainCount; ++i) {
		auto &domain = irDomains[i];
		if (domain.segment != req->segment) continue;
		if (domain.includeAll) fallback = &domain;
		for (unsigned j = 0; j < domain.count; ++j) {
			const auto *s = domain.scopes[j];
			unsigned rid = s[2] | (s[3] << 8);
			unsigned rank;
			if (s[0] == 1) {
				if (rid != req->requester) continue;
				rank = 257;
			} else {
				const unsigned bus = rid >> 8;
				// Validated ancestors have strictly increasing bus numbers.
				if (rid != req->requester &&
				    (bus >= (req->requester >> 8) || req->ancestors[bus] != rid)) continue;
				rank = bus + 1;
			}
			if (rank == best && explicitUnit != &domain) return nullptr;
			if (rank > best) {
				best = rank;
				explicitUnit = &domain;
			}
		}
	}
	auto *selected = explicitUnit ? explicitUnit : fallback;
	return selected;
}

static bool allocateIr(IrDomain *domain, uint8_t vector, unsigned apic,
    uint16_t requester, uint8_t *handle)
{
	if (!domain || domain->nextIndex >= 256) return false;
	uint8_t entry = (uint8_t)domain->nextIndex++;
	if (!pear_ir_program(domain->unit, entry, vector, (uint8_t)apic, requester, true))
		panic("PearVTd: interrupt entry/cache invalidation failed (vector %x)", vector);
	irRouteUnits[vector - firstVector] = domain;
	irRouteIndex[vector - firstVector] = entry;
	*handle = entry;
	return true;
}

static void retireIr(unsigned index)
{
	auto *domain = irRouteUnits[index];
	if (!domain || !pear_ir_program(domain->unit, irRouteIndex[index], 0, 0, 0, false))
		panic("PearVTd: interrupt retirement/cache invalidation failed");
	irRouteUnits[index] = nullptr;
	retiredVectors[index] = true;
}

// Intel VT-d specification §6.5.5: IEC invalidation followed by a
// completed wait drains requests into the destination LAPIC, not out of
// its IRR/ISR. Inspect both on the boot CPU with interrupts disabled and
// the route lock held. An offline CPU or pending vector stays retired.
static void reapIrVectorsOnBootCpu(void *)
{
	if ((unsigned)cpu_number() != boot_cpu_id) return;
	IOSimpleLockLock(routeLock);
	for (unsigned i = 0; i < vectorCount; ++i) {
		if (retiredVectors[i] && !routes[i].owner && !intxLines[i].controller &&
		    !lapic_is_interrupting((uint8_t)(firstVector + i)))
			retiredVectors[i] = false;
	}
	IOSimpleLockUnlock(routeLock);
}

static void reapIrVectors()
{
	// Never cross-call with routeLock held. All remapped routes have a
	// fixed physical destination of the boot CPU.
	if (pearIr) (void)mp_cpus_call(cpu_to_cpumask(boot_cpu_id), SYNC, reapIrVectorsOnBootCpu, nullptr);
}

static void *startIrUnit(uint64_t base, uint8_t width)
{
	auto *registers = reinterpret_cast<void *>(ml_io_map(base, 4096));
	void *table = IOMallocAligned(4096, 4096);
	void *queue = IOMallocAligned(4096, 4096);
	void *completion = IOMallocAligned(4096, 4096);
	if (!registers || !table || !queue || !completion)
		panic("PearVTd: cannot reserve wired interrupt table and queue");
	memset(table, 0, 4096);
	memset(queue, 0, 4096);
	memset(completion, 0, 4096);
	uint64_t tablePa = ml_vtophys((vm_offset_t)table);
	uint64_t queuePa = ml_vtophys((vm_offset_t)queue);
	uint64_t completionPa = ml_vtophys((vm_offset_t)completion);
	auto *unit = pear_ir_start(registers, table, tablePa, queue, queuePa, completion, completionPa, width);
	if (!unit) panic("PearVTd: interrupt-remapping activation failed");
	return unit;
}

static void startVtd()
{
	IORegistryEntry *chosen = IORegistryEntry::fromPath("IODeviceTree:/chosen");
	if (!chosen) return;
	auto *property = OSDynamicCast(OSData, chosen->getProperty("pearOS,vtd-ir"));
	if (!property) {
		chosen->release();
		return; // normal direct MSI/IOAPIC boot
	}
	size_t size = property->getLength();
	const auto *record = static_cast<const uint8_t *>(property->getBytesNoCopy());
	if (size < 8 || memcmp(record, "PIR2", 4) || record[4] < 32 ||
	    record[4] > 64 || !record[5] || record[5] > maxIrDomains || record[6] || record[7])
		panic("PearVTd: bad topology handoff header");
	unsigned width = record[4], count = record[5];
	size_t offset = 8;
	unsigned ioDomain[maxIoApics] = {};
	bool seen[maxIoApics] = {};
	for (unsigned d = 0; d < count; ++d) {
		if (size - offset < 16) panic("PearVTd: truncated domain");
		const auto *header = record + offset;
		auto &domain = irDomains[d];
		memcpy(&domain.base, header, 8);
		domain.segment = header[8] | ((uint16_t)header[9] << 8);
		domain.includeAll = header[10] != 0;
		unsigned ioCount = header[11], scopeCount = header[12] | (header[13] << 8);
		if (header[10] > 1 || header[14] || header[15] || ioCount > maxIoApics ||
		    scopeCount > 255 || !domain.base || (domain.base & 4095) ||
		    domain.base > UINT64_MAX - 4095 || (width != 64 && (domain.base + 4095) >> width))
			panic("PearVTd: invalid domain");
		for (unsigned k = 0; k < d; ++k)
			if (irDomains[k].base == domain.base ||
			    (domain.includeAll && irDomains[k].includeAll && irDomains[k].segment == domain.segment))
				panic("PearVTd: conflicting domains");
		offset += 16;
		if (size - offset < (ioCount + scopeCount) * 4) panic("PearVTd: truncated scopes");
		for (unsigned j = 0; j < ioCount; ++j, offset += 4) {
			const auto *scope = record + offset;
			if (scope[1]) panic("PearVTd: invalid IOAPIC scope");
			unsigned i = 0;
			while (i < ioapicCount && ioapics[i].id != scope[0]) ++i;
			if (i == ioapicCount || seen[i]) panic("PearVTd: ambiguous IOAPIC scope");
			seen[i] = true;
			ioDomain[i] = d;
			ioapics[i].requester = scope[2] | ((uint16_t)scope[3] << 8);
		}
		domain.count = scopeCount;
		for (unsigned j = 0; j < scopeCount; ++j, offset += 4) {
			const auto *scope = record + offset;
			if ((scope[0] != 1 && scope[0] != 2) || scope[1])
				panic("PearVTd: invalid PCI scope");
			memcpy(domain.scopes[j], scope, 4);
			for (unsigned k = 0; k < d; ++k) {
				if (irDomains[k].segment != domain.segment) continue;
				for (unsigned l = 0; l < irDomains[k].count; ++l)
					if (!memcmp(irDomains[k].scopes[l], scope, 4))
						panic("PearVTd: conflicting PCI scope");
			}
		}
	}
	if (offset != size || !ioapicCount) panic("PearVTd: incomplete topology");
	chosen->release();
	// Validate all IOAPICs before enabling any remapping unit.
	for (unsigned i = 0; i < ioapicCount; ++i) {
		auto &io = ioapics[i];
		if (!seen[i] || io.version < 0x20) panic("PearVTd: unsupported IOAPIC");
		for (unsigned pin = 0; pin < io.count; ++pin) {
			uint32_t rte = ioRead(&io, 0x10 + 2 * pin);
			if (!(rte & (1U << 16)) || (rte & (1U << 14)))
				panic("PearVTd: firmware IOAPIC route not quiescent");
		}
	}
	for (unsigned i = 0; i < count; ++i)
		irDomains[i].unit = startIrUnit(irDomains[i].base, (uint8_t)width);
	for (unsigned i = 0; i < ioapicCount; ++i)
		ioapics[i].irUnit = &irDomains[ioDomain[i]];
	irDomainCount = count;
	pearIr = true;
	IOLog("PearVTd: interrupt remapping enabled; %u domains, %u IOAPICs, DMA translation off\n", count, ioapicCount);
}
