// SPDX-License-Identifier: MIT
// Included by the x86 platform expert after IOAPIC discovery. The Rust
// controller owns register sequencing and queued IEC invalidation.
extern "C" {
void *pear_ir_start(void *, void *, uint64_t, void *, uint64_t, void *, uint64_t, uint8_t);
bool pear_ir_program(void *, uint8_t, uint8_t, uint8_t, uint16_t, bool);
void pear_ir_msi(uint8_t, uint32_t *, uint32_t *);
void pear_ir_ioapic(uint8_t, uint8_t, uint32_t, uint32_t *, uint32_t *);
}

struct MsiMessage { uint32_t segment, requester, address, data, rootBridge; };
static bool irIncludeAll;
static uint8_t irScopes[255][4];
static unsigned irScopeCount;
static bool irCovers(const MsiMessage *req)
{
	if (!req || req->segment || req->requester > 0xffff) return false;
	if (irIncludeAll) return true;
	for (unsigned i = 0; i < irScopeCount; ++i) {
		const auto *s = irScopes[i];
		unsigned rid = s[2] | (s[3] << 8);
		if ((req->requester <= 0xff && rid == req->requester) ||
		    (s[0] == 2 && req->rootBridge == rid)) return true;
	}
	return false;
}
static void *pearIr;
// IEC invalidation drains the IOMMU, not the LAPIC IRR/ISR. Do not recycle
// remapped vectors until an explicit cross-CPU drain protocol is available.
static bool retiredVectors[vectorCount];

static void programIr(uint8_t vector, unsigned apic, uint16_t requester, bool present)
{
	if (!pear_ir_program(pearIr, vector, vector, (uint8_t)apic, requester, present))
		panic("PearVTd: interrupt entry/cache invalidation failed (vector %x)", vector);
}

static void retireIr(unsigned index)
{
	programIr((uint8_t)(firstVector + index), 0, 0, false);
	retiredVectors[index] = true;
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
	uint8_t record[1064] = {};
	size_t size = property->getLength();
	if (size < 16 || size > sizeof(record)) panic("PearVTd: bad topology handoff length");
	memcpy(record, property->getBytesNoCopy(), size);
	chosen->release();
	uint64_t base;
	memcpy(&base, record, sizeof(base));
	unsigned count = record[8], width = record[9];
	if (!count || count != ioapicCount || count > maxIoApics || size != 12 + count * 4 + record[11] * 4 ||
	    width < 32 || width > 64 || record[10] > 1 || !base || (base & 4095) ||
	    base > UINT64_MAX - 4095 || (width != 64 && (base + 4095) >> width))
		panic("PearVTd: unsupported topology handoff");
	irIncludeAll = record[10] != 0;
	irScopeCount = record[11];
	for (unsigned i = 0; i < irScopeCount; ++i) {
		const auto *s = record + 12 + count * 4 + i * 4;
		if ((s[0] != 1 && s[0] != 2) || s[1] || s[3]) panic("PearVTd: invalid requester scope");
		memcpy(irScopes[i], s, 4);
	}
	// All firmware interrupt sources must be masked before making
	// compatibility-format interrupts invalid. Match by MADT IOAPIC ID.
	for (unsigned i = 0; i < ioapicCount; ++i) {
		auto &io = ioapics[i];
		if (io.version < 0x20) panic("PearVTd: IOAPIC lacks directed EOI");
		bool matched = false;
		for (unsigned j = 0; j < count; ++j) {
			const uint8_t *scope = record + 12 + j * 4;
			if (scope[1]) panic("PearVTd: invalid IOAPIC scope");
			if (scope[0] != io.id) continue;
			if (matched) panic("PearVTd: ambiguous IOAPIC scope");
			matched = true;
			io.requester = scope[2] | ((uint16_t)scope[3] << 8);
		}
		if (!matched) panic("PearVTd: missing IOAPIC scope");
		for (unsigned pin = 0; pin < io.count; ++pin) {
			uint32_t rte = ioRead(&io, 0x10 + 2 * pin);
			if (!(rte & (1U << 16)) || (rte & (1U << 14)))
				panic("PearVTd: firmware IOAPIC route not quiescent");
		}
	}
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
	pearIr = pear_ir_start(registers, table, tablePa, queue, queuePa, completion, completionPa, (uint8_t)width);
	if (!pearIr) panic("PearVTd: interrupt-remapping activation failed");
	IOLog("PearVTd: interrupt remapping enabled; %u IOAPICs, DMA translation off\n", count);
}
