// SPDX-License-Identifier: MIT
// Worker-only bridge to the freestanding Rust interpreter. Never enter this
// code from the SCI interrupt filter or while the route lock is held.
extern "C" {
void *pear_vm_create(const void *, size_t, bool);
int pear_vm_event(void *, uint8_t, bool);
void *pear_aml_alloc(size_t, size_t);
void pear_aml_free(void *, size_t);
void pear_aml_abort(void) __attribute__((noreturn));
void pear_aml_log(const char *, size_t);
uint64_t pear_aml_time(void);
void pear_aml_delay(uint32_t);
bool pear_aml_port(uint16_t, unsigned, bool, uint32_t *);
bool pear_aml_ec_port(uint16_t, bool, uint8_t *);
bool pear_aml_ec_gpe_allowed(uint8_t);
uint32_t pear_aml_pci(unsigned, uint16_t, uint8_t, uint8_t, uint8_t);

// The PCI provider is a non-unloadable booter kext. Publish its callback
// once, after the initial scan, and invoke it only from the SCI worker.
using PearPciEvent = uint32_t (*)(unsigned, uint16_t, uint8_t, uint8_t, uint8_t);
static PearPciEvent pciEvent;
using PearPciConfigRead = bool (*)(uint16_t, uint8_t, uint8_t, uint8_t, uint8_t, uint32_t *);
static PearPciConfigRead pciConfigRead;
bool pear_aml_pci_read(uint16_t segment, uint8_t bus, uint8_t dev, uint8_t fn, uint8_t reg, uint32_t *value)
{
	// The release publication of pciEvent also publishes the read callback.
	if (!__atomic_load_n(&pciEvent, __ATOMIC_ACQUIRE) || !pciConfigRead) return false;
	return pciConfigRead(segment, bus, dev, fn, reg, value);
}
static bool ecPortOwner;
static uint16_t amlPmTimer;
static uint8_t ecGpeMask[32];
bool pear_aml_ec_gpe_allowed(uint8_t number)
{
	return ecPortOwner && (ecGpeMask[number / 8] & (1U << (number % 8)));
}
bool pear_aml_ec_port(uint16_t port, bool write, uint8_t *value)
{
	// This path is reachable only from the opt-in EC owner on the SCI worker.
	if (!ecPortOwner || !value || (port != 0x62 && port != 0x66)) return false;
	if (write) outb(port, *value);
	else *value = inb(port);
	return true;
}
uint32_t pear_aml_pci(unsigned op, uint16_t seg, uint8_t bus, uint8_t dev, uint8_t fn)
{
	auto handler = __atomic_load_n(&pciEvent, __ATOMIC_ACQUIRE);
	return handler ? handler(op, seg, bus, dev, fn) : UINT32_MAX;
}

void *pear_aml_alloc(size_t size, size_t align)
{
	return IOMallocAligned(size, align < sizeof(void *) ? sizeof(void *) : align);
}
void pear_aml_free(void *ptr, size_t size) { IOFreeAligned(ptr, size); }
void pear_aml_abort(void) { panic("PearAML: interpreter panic"); }
void pear_aml_log(const char *bytes, size_t size)
{
	IOLog("PearAML: %.*s\n", (int)size, bytes);
}
uint64_t pear_aml_time(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}
void pear_aml_delay(uint32_t us)
{
	if (us >= 1000) IOSleep(us / 1000);
	if (us % 1000) IODelay(us % 1000);
}

// The q35 ACPI PCI-hotplug controller has 32-bit registers. Permit status
// reads and bus selection. Rust additionally gates the eject register on
// driver quiescence, the selected bridge and the exact single-slot mask.
bool pear_aml_port(uint16_t port, unsigned width, bool write, uint32_t *value)
{
	if (!value) return false;
	if (!write && width == 4 && amlPmTimer && port == amlPmTimer) {
		*value = inl(port);
		return true;
	}
	if (width != 4 || (write ? (port != 0xcd0 && port != 0xcc8) : (port != 0xcc0 && port != 0xcc4))) {
		IOLog("PearAML: refused SystemIO port=0x%x width=%u write=%u\n", port, width, write);
		return false;
	}
	if (write) outl(port, *value);
	else *value = inl(port);
	return true;
}
}

static void *pearVm;
static bool pear_aml_start(bool enableEC)
{
	IORegistryEntry *chosen = IORegistryEntry::fromPath("IODeviceTree:/chosen");
	if (!chosen) return false;
	auto *tables = OSDynamicCast(OSData, chosen->getProperty("pearOS,aml-tables"));
	ecPortOwner = enableEC;
	amlPmTimer = acpi_get_pm_timer_port();
	if (amlPmTimer) IOLog("PearAML: read-only FADT PM timer port=0x%x\n", amlPmTimer);
	if (tables) pearVm = pear_vm_create(tables->getBytesNoCopy(), tables->getLength(), enableEC);
	if (!pearVm) ecPortOwner = false;
	chosen->release();
	if (!pearVm) IOLog("PearAML: runtime unavailable\n");
	return pearVm != nullptr;
}
static int pear_aml_trigger(unsigned number)
{
	return number < 256 ? pear_vm_event(pearVm, (uint8_t)number, false) : 0;
}
static int pear_aml_gpe(unsigned number)
{
	if (number >= 256) return -1;
	int result = pear_vm_event(pearVm, (uint8_t)number, true);
	if (!result) IOLog("PearAML: GPE 0x%02x complete\n", number);
	return result;
}
