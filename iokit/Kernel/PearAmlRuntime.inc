// SPDX-License-Identifier: MIT
// Worker-only bridge to the freestanding Rust interpreter. Never enter this
// code from the SCI interrupt filter or while the route lock is held.
extern "C" {
void *pear_vm_create(const void *, size_t);
int pear_vm_event(void *, uint8_t, bool);
void *pear_aml_alloc(size_t, size_t);
void pear_aml_free(void *, size_t);
void pear_aml_abort(void) __attribute__((noreturn));
void pear_aml_log(const char *, size_t);
uint64_t pear_aml_time(void);
void pear_aml_delay(uint32_t);
bool pear_aml_port(uint16_t, unsigned, bool, uint32_t *);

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
// reads and bus selection only; ejection requires driver quiescence first.
bool pear_aml_port(uint16_t port, unsigned width, bool write, uint32_t *value)
{
	if (width != 4 || (write ? port != 0xcd0 : (port != 0xcc0 && port != 0xcc4))) {
		IOLog("PearAML: refused SystemIO port=0x%x width=%u write=%u\n", port, width, write);
		return false;
	}
	if (write) outl(port, *value);
	else *value = inl(port);
	return true;
}
}

static void *pearVm;
static bool pear_aml_start(void)
{
	IORegistryEntry *chosen = IORegistryEntry::fromPath("IODeviceTree:/chosen");
	if (!chosen) return false;
	auto *tables = OSDynamicCast(OSData, chosen->getProperty("pearOS,aml-tables"));
	if (tables) pearVm = pear_vm_create(tables->getBytesNoCopy(), tables->getLength());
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
