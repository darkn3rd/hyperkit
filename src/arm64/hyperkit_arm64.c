/*-
 * Copyright (c) 2026 hyperkit contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * hyperkit for Apple silicon: boots an arm64 Linux kernel under
 * Hypervisor.framework with an in-kernel GICv3, the architected virtual
 * timer, PSCI over HVC and a PL011 console on stdio.
 *
 * The command line follows the x86 hyperkit where it makes sense; options
 * that only mean something on x86 are accepted and ignored.
 */

#include <errno.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <xhyve/arm64/arm64.h>

#define PSCI_VERSION		0x84000000u
#define PSCI_CPU_SUSPEND_32	0x84000001u
#define PSCI_CPU_SUSPEND_64	0xc4000001u
#define PSCI_CPU_OFF		0x84000002u
#define PSCI_CPU_ON_32		0x84000003u
#define PSCI_CPU_ON_64		0xc4000003u
#define PSCI_AFFINITY_INFO_32	0x84000004u
#define PSCI_AFFINITY_INFO_64	0xc4000004u
#define PSCI_MIGRATE_INFO_TYPE	0x84000006u
#define PSCI_SYSTEM_OFF		0x84000008u
#define PSCI_SYSTEM_RESET	0x84000009u
#define PSCI_FEATURES		0x8400000au

#define PSCI_SUCCESS		0
#define PSCI_NOT_SUPPORTED	(-1)
#define PSCI_INVALID_PARAMS	(-2)
#define PSCI_ALREADY_ON		(-4)
#define PSCI_ON_PENDING		(-5)
#define PSCI_TOS_NOT_PRESENT	2

#define ESR_EC(esr)		(((esr) >> 26) & 0x3f)
#define ESR_ISS(esr)		((esr) & 0x1ffffff)
#define EC_WFX			0x01
#define EC_HVC64		0x16
#define EC_SMC64		0x17
#define EC_SYSREG		0x18
#define EC_DABT_LOWER		0x24

#define DABT_ISV		(1u << 24)
#define DABT_SSE		(1u << 21)
#define DABT_SF			(1u << 15)
#define DABT_CM			(1u << 8)
#define DABT_WNR		(1u << 6)

#define PSTATE_EL1H_DAIF	0x3c5	/* EL1h, D/A/I/F masked */
#define CNTV_CTL_ENABLE		(1u << 0)
#define CNTV_CTL_IMASK		(1u << 1)
#define CNTV_CTL_ISTATUS	(1u << 2)

#define WFI_MAX_SLEEP_NS	1000000ULL	/* see vcpu_wfi() */
#define UART_CLOCK_HZ		24000000u
#define IRQ_TYPE_LEVEL_HIGH	4u
#define GIC_SPI			0u
#define GIC_PPI			1u
#define PHANDLE_GIC		1u
#define PHANDLE_CLK		2u

enum cpu_power { CPU_OFF, CPU_ON_PENDING, CPU_ON };

struct vcpu {
	int id;
	pthread_t thread;
	hv_vcpu_t hv;
	hv_vcpu_exit_t *exit;
	enum cpu_power power;		/* vm_lock */
	uint64_t entry;			/* vm_lock */
	uint64_t context;		/* vm_lock */
	uint64_t sctlr_reset;
	bool vtimer_masked;
};

static const char *progname;
static struct vcpu vcpus[ARM64_MAX_VCPUS];
static int ncpus = 1;
static bool exit_on_unhandled;
static char *pidfile;
static uint32_t vtimer_intid = 27;
static mach_timebase_info_data_t timebase;

/* vm_lock protects vCPU power state and wakes vCPUs sleeping in WFI. */
static pthread_mutex_t vm_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t vm_cond = PTHREAD_COND_INITIALIZER;
static int vcpus_created;
static uint64_t irq_events;

static void vm_exit(int code) __attribute__((noreturn));

static void __attribute__((noreturn, format(printf, 1, 2)))
fatal(const char *fmt, ...)
{
	va_list ap;

	fprintf(stderr, "\r\nhyperkit: ");
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fprintf(stderr, "\r\n");
	vm_exit(100);
}

static void
check(hv_return_t r, const char *what)
{
	if (r != HV_SUCCESS)
		fatal("%s failed: %#x", what, (unsigned)r);
}

/* ---- guest registers ---------------------------------------------------- */

static uint64_t
xreg(struct vcpu *v, unsigned n)
{
	uint64_t val;

	if (n == 31)
		return 0;	/* XZR */
	check(hv_vcpu_get_reg(v->hv, (hv_reg_t)(HV_REG_X0 + n), &val),
	    "hv_vcpu_get_reg");
	return val;
}

static void
set_xreg(struct vcpu *v, unsigned n, uint64_t val)
{
	if (n == 31)
		return;
	check(hv_vcpu_set_reg(v->hv, (hv_reg_t)(HV_REG_X0 + n), val),
	    "hv_vcpu_set_reg");
}

static void
advance_pc(struct vcpu *v)
{
	uint64_t pc;

	check(hv_vcpu_get_reg(v->hv, HV_REG_PC, &pc), "hv_vcpu_get_reg(PC)");
	check(hv_vcpu_set_reg(v->hv, HV_REG_PC, pc + 4), "hv_vcpu_set_reg(PC)");
}

/* ---- interrupts and idle ------------------------------------------------ */

static void
kick_vcpus(void)
{
	pthread_mutex_lock(&vm_lock);
	irq_events++;
	pthread_cond_broadcast(&vm_cond);
	pthread_mutex_unlock(&vm_lock);
}

static void
uart_irq(bool level)
{
	arm64_set_spi(ARM64_UART_SPI, level);
	if (level)
		kick_vcpus();
}

/*
 * After a VTIMER_ACTIVATED exit the framework masks the timer; make its PPI
 * pending in the GIC and unmask once the guest has stopped it firing.
 */
static void
vtimer_fired(struct vcpu *v)
{
	if (__builtin_available(macOS 15.0, *))
		check(hv_gic_set_redistributor_reg(v->hv,
		    HV_GIC_REDISTRIBUTOR_REG_GICR_ISPENDR0, 1ULL << vtimer_intid),
		    "hv_gic_set_redistributor_reg(ISPENDR0)");
	v->vtimer_masked = true;
}

static void
vtimer_sync(struct vcpu *v)
{
	uint64_t ctl;

	if (!v->vtimer_masked)
		return;
	check(hv_vcpu_get_sys_reg(v->hv, HV_SYS_REG_CNTV_CTL_EL0, &ctl),
	    "hv_vcpu_get_sys_reg(CNTV_CTL_EL0)");
	if ((ctl & (CNTV_CTL_ENABLE | CNTV_CTL_IMASK | CNTV_CTL_ISTATUS)) !=
	    (CNTV_CTL_ENABLE | CNTV_CTL_ISTATUS)) {
		check(hv_vcpu_set_vtimer_mask(v->hv, false),
		    "hv_vcpu_set_vtimer_mask");
		v->vtimer_masked = false;
	}
}

static bool
local_irq_pending(struct vcpu *v)
{
	uint64_t pending = 0, enabled = 0;

	if (__builtin_available(macOS 15.0, *)) {
		hv_gic_get_redistributor_reg(v->hv,
		    HV_GIC_REDISTRIBUTOR_REG_GICR_ISPENDR0, &pending);
		hv_gic_get_redistributor_reg(v->hv,
		    HV_GIC_REDISTRIBUTOR_REG_GICR_ISENABLER0, &enabled);
	}
	return (pending & enabled) != 0;
}

/*
 * Sleep until something may have woken the vCPU: a device interrupt, the
 * virtual timer deadline, or at most WFI_MAX_SLEEP_NS. The GIC cannot tell
 * us when another vCPU sends this one an SGI, so the bounded sleep is what
 * picks those up. Returning early is always allowed for WFI.
 */
static void
vcpu_wfi(struct vcpu *v)
{
	uint64_t seen, ctl, cval, offset, now, delta, sleep_ns = WFI_MAX_SLEEP_NS;
	struct timespec ts;

	seen = __atomic_load_n(&irq_events, __ATOMIC_ACQUIRE);
	if (local_irq_pending(v))
		return;

	check(hv_vcpu_get_sys_reg(v->hv, HV_SYS_REG_CNTV_CTL_EL0, &ctl),
	    "hv_vcpu_get_sys_reg(CNTV_CTL_EL0)");
	if ((ctl & (CNTV_CTL_ENABLE | CNTV_CTL_IMASK)) == CNTV_CTL_ENABLE) {
		check(hv_vcpu_get_sys_reg(v->hv, HV_SYS_REG_CNTV_CVAL_EL0, &cval),
		    "hv_vcpu_get_sys_reg(CNTV_CVAL_EL0)");
		check(hv_vcpu_get_vtimer_offset(v->hv, &offset),
		    "hv_vcpu_get_vtimer_offset");
		now = mach_absolute_time() - offset;
		if (cval <= now)
			return;
		delta = cval - now;
		if (delta < WFI_MAX_SLEEP_NS * timebase.denom / timebase.numer)
			sleep_ns = delta * timebase.numer / timebase.denom;
	}

	ts.tv_sec = 0;
	ts.tv_nsec = (long)sleep_ns;
	pthread_mutex_lock(&vm_lock);
	if (irq_events == seen)
		pthread_cond_timedwait_relative_np(&vm_cond, &vm_lock, &ts);
	pthread_mutex_unlock(&vm_lock);
}

/* ---- MMIO --------------------------------------------------------------- */

static void
unhandled_mmio(const char *op, uint64_t gpa, unsigned size)
{
	static int reported;

	if (exit_on_unhandled)
		fatal("unhandled MMIO %s of %u bytes at %#llx", op, size,
		    (unsigned long long)gpa);
	if (reported++ < 16)
		fprintf(stderr, "\r\nhyperkit: ignoring MMIO %s of %u bytes at "
		    "%#llx\r\n", op, size, (unsigned long long)gpa);
}

static bool
in_uart(uint64_t gpa)
{
	return gpa >= ARM64_UART_BASE && gpa < ARM64_UART_BASE + ARM64_UART_SIZE;
}

static uint64_t
mmio_read(uint64_t gpa, unsigned size)
{
	if (in_uart(gpa))
		return pl011_read(gpa - ARM64_UART_BASE);
	unhandled_mmio("read", gpa, size);
	return 0;
}

static void
mmio_write(uint64_t gpa, unsigned size, uint64_t val)
{
	if (in_uart(gpa)) {
		pl011_write(gpa - ARM64_UART_BASE, (uint32_t)val);
		return;
	}
	unhandled_mmio("write", gpa, size);
}

static void
handle_data_abort(struct vcpu *v, uint64_t iss, uint64_t gpa)
{
	unsigned size, srt, shift;
	uint64_t val;

	if (iss & DABT_CM) {
		/* Cache maintenance on an address with no RAM: nothing to do. */
		advance_pc(v);
		return;
	}
	if (!(iss & DABT_ISV))
		fatal("data abort at %#llx without instruction syndrome "
		    "(ISS %#llx)", (unsigned long long)gpa,
		    (unsigned long long)iss);

	size = 1u << ((iss >> 22) & 3);
	srt = (iss >> 16) & 0x1f;

	if (iss & DABT_WNR) {
		val = xreg(v, srt);
		if (size < 8)
			val &= (1ULL << (size * 8)) - 1;
		mmio_write(gpa, size, val);
	} else {
		val = mmio_read(gpa, size);
		if ((iss & DABT_SSE) && size < 8) {
			shift = 64 - size * 8;
			val = (uint64_t)((int64_t)(val << shift) >> shift);
		}
		if (!(iss & DABT_SF))
			val &= 0xffffffffULL;
		set_xreg(v, srt, val);
	}
	advance_pc(v);
}

/*
 * Trapped system register accesses (debug, PMU and similar) read as zero
 * and ignore writes.
 */
static void
handle_sysreg(struct vcpu *v, uint64_t iss)
{
	if (iss & 1)
		set_xreg(v, (iss >> 5) & 0x1f, 0);
	advance_pc(v);
}

/* ---- PSCI --------------------------------------------------------------- */

static int64_t
psci_cpu_on(uint64_t target, uint64_t entry, uint64_t context)
{
	struct vcpu *t;
	int64_t ret = PSCI_SUCCESS;

	/* Only Aff0 is used: MPIDR_EL1 of vCPU n is n. */
	if ((target & 0xff00ffff00ULL) != 0 || (target & 0xff) >= (uint64_t)ncpus)
		return PSCI_INVALID_PARAMS;
	t = &vcpus[target & 0xff];

	pthread_mutex_lock(&vm_lock);
	switch (t->power) {
	case CPU_ON:
		ret = PSCI_ALREADY_ON;
		break;
	case CPU_ON_PENDING:
		ret = PSCI_ON_PENDING;
		break;
	case CPU_OFF:
		t->entry = entry;
		t->context = context;
		t->power = CPU_ON_PENDING;
		pthread_cond_broadcast(&vm_cond);
		break;
	}
	pthread_mutex_unlock(&vm_lock);
	return ret;
}

static int64_t
psci_affinity_info(uint64_t target, uint64_t level)
{
	enum cpu_power p;

	if (level != 0 || (target & 0xff) >= (uint64_t)ncpus)
		return PSCI_INVALID_PARAMS;
	pthread_mutex_lock(&vm_lock);
	p = vcpus[target & 0xff].power;
	pthread_mutex_unlock(&vm_lock);
	return p == CPU_ON ? 0 : p == CPU_OFF ? 1 : 2;
}

static int64_t
psci_features(uint32_t fn)
{
	switch (fn) {
	case PSCI_VERSION:
	case PSCI_CPU_SUSPEND_32:
	case PSCI_CPU_SUSPEND_64:
	case PSCI_CPU_OFF:
	case PSCI_CPU_ON_32:
	case PSCI_CPU_ON_64:
	case PSCI_AFFINITY_INFO_32:
	case PSCI_AFFINITY_INFO_64:
	case PSCI_MIGRATE_INFO_TYPE:
	case PSCI_SYSTEM_OFF:
	case PSCI_SYSTEM_RESET:
	case PSCI_FEATURES:
		return PSCI_SUCCESS;
	default:
		return PSCI_NOT_SUPPORTED;
	}
}

/* Returns true if the calling vCPU turned itself off. */
static bool
handle_hvc(struct vcpu *v)
{
	uint32_t fn = (uint32_t)xreg(v, 0);
	uint64_t a1 = xreg(v, 1), a2 = xreg(v, 2), a3 = xreg(v, 3);
	int64_t ret;

	switch (fn) {
	case PSCI_VERSION:
		ret = 0x10000;	/* 1.0 */
		break;
	case PSCI_CPU_SUSPEND_32:
	case PSCI_CPU_SUSPEND_64:
		vcpu_wfi(v);
		ret = PSCI_SUCCESS;
		break;
	case PSCI_CPU_OFF:
		pthread_mutex_lock(&vm_lock);
		v->power = CPU_OFF;
		pthread_mutex_unlock(&vm_lock);
		return true;
	case PSCI_CPU_ON_32:
		a1 &= 0xffffffffULL;
		a2 &= 0xffffffffULL;
		a3 &= 0xffffffffULL;
		ret = psci_cpu_on(a1, a2, a3);
		break;
	case PSCI_CPU_ON_64:
		ret = psci_cpu_on(a1, a2, a3);
		break;
	case PSCI_AFFINITY_INFO_32:
	case PSCI_AFFINITY_INFO_64:
		ret = psci_affinity_info(a1, a2);
		break;
	case PSCI_MIGRATE_INFO_TYPE:
		ret = PSCI_TOS_NOT_PRESENT;
		break;
	case PSCI_SYSTEM_OFF:
		vm_exit(0);
	case PSCI_SYSTEM_RESET:
		vm_exit(2);
	case PSCI_FEATURES:
		ret = psci_features((uint32_t)a1);
		break;
	default:
		ret = PSCI_NOT_SUPPORTED;
		break;
	}
	set_xreg(v, 0, (uint64_t)ret);
	return false;
}

/* ---- vCPU threads ------------------------------------------------------- */

/* Runs the vCPU until it powers itself off through PSCI. */
static void
vcpu_run(struct vcpu *v)
{
	uint64_t esr;

	for (;;) {
		vtimer_sync(v);
		check(hv_vcpu_run(v->hv), "hv_vcpu_run");

		/* An integer, so unknown future reasons reach default. */
		switch ((uint32_t)v->exit->reason) {
		case HV_EXIT_REASON_EXCEPTION:
			esr = v->exit->exception.syndrome;
			switch (ESR_EC(esr)) {
			case EC_WFX:
				if (!(esr & 1))
					vcpu_wfi(v);	/* WFE just yields */
				advance_pc(v);
				break;
			case EC_HVC64:
				/* The return address is already past the HVC. */
				if (handle_hvc(v))
					return;
				break;
			case EC_SMC64:
				set_xreg(v, 0, (uint64_t)(int64_t)PSCI_NOT_SUPPORTED);
				advance_pc(v);
				break;
			case EC_SYSREG:
				handle_sysreg(v, ESR_ISS(esr));
				break;
			case EC_DABT_LOWER:
				handle_data_abort(v, ESR_ISS(esr),
				    v->exit->exception.physical_address);
				break;
			default:
				fatal("vCPU %d: unhandled exception class %#llx "
				    "(ESR %#llx, VA %#llx, IPA %#llx)", v->id,
				    (unsigned long long)ESR_EC(esr),
				    (unsigned long long)esr,
				    (unsigned long long)v->exit->exception.virtual_address,
				    (unsigned long long)v->exit->exception.physical_address);
			}
			break;
		case HV_EXIT_REASON_VTIMER_ACTIVATED:
			vtimer_fired(v);
			break;
		case HV_EXIT_REASON_CANCELED:
			break;
		case HV_EXIT_REASON_UNKNOWN:
		default:
			fatal("vCPU %d: unexpected exit reason %u", v->id,
			    (unsigned)v->exit->reason);
		}
	}
}

static void *
vcpu_thread(void *arg)
{
	struct vcpu *v = arg;
	const struct arm64_gic_layout *gic = arm64_gic();
	hv_ipa_t redist;
	char name[16];
	unsigned i;

	snprintf(name, sizeof(name), "vcpu%d", v->id);
	pthread_setname_np(name);

	/*
	 * A vCPU belongs to the thread that creates it. The GIC hands out
	 * redistributor frames in creation order, so create them in ID order
	 * to keep frame n with vCPU n as the device tree describes.
	 */
	pthread_mutex_lock(&vm_lock);
	while (vcpus_created != v->id)
		pthread_cond_wait(&vm_cond, &vm_lock);
	pthread_mutex_unlock(&vm_lock);
	check(hv_vcpu_create(&v->hv, &v->exit, NULL), "hv_vcpu_create");
	check(hv_vcpu_set_sys_reg(v->hv, HV_SYS_REG_MPIDR_EL1, (uint64_t)v->id),
	    "hv_vcpu_set_sys_reg(MPIDR_EL1)");
	check(hv_vcpu_get_sys_reg(v->hv, HV_SYS_REG_SCTLR_EL1, &v->sctlr_reset),
	    "hv_vcpu_get_sys_reg(SCTLR_EL1)");
	if (__builtin_available(macOS 15.0, *)) {
		check(hv_gic_get_redistributor_base(v->hv, &redist),
		    "hv_gic_get_redistributor_base");
		if (redist != gic->redist_base + (uint64_t)v->id * gic->redist_size)
			fatal("vCPU %d redistributor is at %#llx, expected %#llx",
			    v->id, (unsigned long long)redist,
			    (unsigned long long)(gic->redist_base +
			    (uint64_t)v->id * gic->redist_size));
	}

	pthread_mutex_lock(&vm_lock);
	vcpus_created++;
	pthread_cond_broadcast(&vm_cond);
	pthread_mutex_unlock(&vm_lock);

	for (;;) {
		pthread_mutex_lock(&vm_lock);
		while (v->power != CPU_ON_PENDING)
			pthread_cond_wait(&vm_cond, &vm_lock);
		v->power = CPU_ON;
		check(hv_vcpu_set_reg(v->hv, HV_REG_PC, v->entry), "set PC");
		set_xreg(v, 0, v->context);
		pthread_mutex_unlock(&vm_lock);

		for (i = 1; i < 31; i++)
			set_xreg(v, i, 0);
		check(hv_vcpu_set_reg(v->hv, HV_REG_CPSR, PSTATE_EL1H_DAIF),
		    "set CPSR");
		check(hv_vcpu_set_sys_reg(v->hv, HV_SYS_REG_SCTLR_EL1,
		    v->sctlr_reset), "set SCTLR_EL1");

		vcpu_run(v);
	}
}

/* ---- device tree -------------------------------------------------------- */

static size_t
build_dtb(const struct arm64_boot *boot, const char *cmdline, void **blob)
{
	static const char *const psci_compat[] = { "arm,psci-1.0", "arm,psci-0.2" };
	static const char *const uart_compat[] = { "arm,pl011", "arm,primecell" };
	static const char *const uart_clocks[] = { "uartclk", "apb_pclk" };
	const struct arm64_gic_layout *gic = arm64_gic();
	uint64_t mem = arm64_mem_size(), seed, redist_len;
	uint32_t ppi_virt = 11, ppi_phys = 14, ppi_hyp = 10;
	uint32_t id, cells[16];
	struct fdt *f = fdt_create();
	char node[64];
	size_t len;
	int i;

	if (__builtin_available(macOS 15.0, *)) {
		if (hv_gic_get_intid(HV_GIC_INT_EL1_VIRTUAL_TIMER, &id) == 0)
			ppi_virt = id - 16;
		if (hv_gic_get_intid(HV_GIC_INT_EL1_PHYSICAL_TIMER, &id) == 0)
			ppi_phys = id - 16;
		if (hv_gic_get_intid(HV_GIC_INT_EL2_PHYSICAL_TIMER, &id) == 0)
			ppi_hyp = id - 16;
	}

	fdt_begin_node(f, "");
	fdt_prop_u32(f, "#address-cells", 2);
	fdt_prop_u32(f, "#size-cells", 2);
	fdt_prop_str(f, "compatible", "hyperkit,arm64");
	fdt_prop_str(f, "model", "hyperkit");
	fdt_prop_u32(f, "interrupt-parent", PHANDLE_GIC);

	fdt_begin_node(f, "chosen");
	if (cmdline != NULL)
		fdt_prop_str(f, "bootargs", cmdline);
	snprintf(node, sizeof(node), "/pl011@%llx",
	    (unsigned long long)ARM64_UART_BASE);
	fdt_prop_str(f, "stdout-path", node);
	if (boot->initrd_start != 0) {
		fdt_prop_u64(f, "linux,initrd-start", boot->initrd_start);
		fdt_prop_u64(f, "linux,initrd-end", boot->initrd_end);
	}
	arc4random_buf(&seed, sizeof(seed));
	fdt_prop_u64(f, "kaslr-seed", seed);
	fdt_end_node(f);

	snprintf(node, sizeof(node), "memory@%llx",
	    (unsigned long long)ARM64_RAM_BASE);
	fdt_begin_node(f, node);
	fdt_prop_str(f, "device_type", "memory");
	cells[0] = (uint32_t)(ARM64_RAM_BASE >> 32);
	cells[1] = (uint32_t)ARM64_RAM_BASE;
	cells[2] = (uint32_t)(mem >> 32);
	cells[3] = (uint32_t)mem;
	fdt_prop_cells(f, "reg", cells, 4);
	fdt_end_node(f);

	fdt_begin_node(f, "cpus");
	fdt_prop_u32(f, "#address-cells", 1);
	fdt_prop_u32(f, "#size-cells", 0);
	for (i = 0; i < ncpus; i++) {
		snprintf(node, sizeof(node), "cpu@%d", i);
		fdt_begin_node(f, node);
		fdt_prop_str(f, "device_type", "cpu");
		fdt_prop_str(f, "compatible", "arm,arm-v8");
		fdt_prop_u32(f, "reg", (uint32_t)i);
		fdt_prop_str(f, "enable-method", "psci");
		fdt_end_node(f);
	}
	fdt_end_node(f);

	fdt_begin_node(f, "psci");
	fdt_prop_strs(f, "compatible", psci_compat, 2);
	fdt_prop_str(f, "method", "hvc");
	fdt_end_node(f);

	fdt_begin_node(f, "timer");
	fdt_prop_str(f, "compatible", "arm,armv8-timer");
	cells[0] = GIC_PPI; cells[1] = 13; cells[2] = IRQ_TYPE_LEVEL_HIGH;
	cells[3] = GIC_PPI; cells[4] = ppi_phys; cells[5] = IRQ_TYPE_LEVEL_HIGH;
	cells[6] = GIC_PPI; cells[7] = ppi_virt; cells[8] = IRQ_TYPE_LEVEL_HIGH;
	cells[9] = GIC_PPI; cells[10] = ppi_hyp; cells[11] = IRQ_TYPE_LEVEL_HIGH;
	fdt_prop_cells(f, "interrupts", cells, 12);
	fdt_prop_empty(f, "always-on");
	fdt_end_node(f);

	redist_len = (uint64_t)ncpus * gic->redist_size;
	snprintf(node, sizeof(node), "intc@%llx",
	    (unsigned long long)gic->dist_base);
	fdt_begin_node(f, node);
	fdt_prop_str(f, "compatible", "arm,gic-v3");
	fdt_prop_u32(f, "#interrupt-cells", 3);
	fdt_prop_empty(f, "interrupt-controller");
	fdt_prop_u32(f, "#redistributor-regions", 1);
	cells[0] = (uint32_t)(gic->dist_base >> 32);
	cells[1] = (uint32_t)gic->dist_base;
	cells[2] = (uint32_t)(gic->dist_size >> 32);
	cells[3] = (uint32_t)gic->dist_size;
	cells[4] = (uint32_t)(gic->redist_base >> 32);
	cells[5] = (uint32_t)gic->redist_base;
	cells[6] = (uint32_t)(redist_len >> 32);
	cells[7] = (uint32_t)redist_len;
	fdt_prop_cells(f, "reg", cells, 8);
	fdt_prop_u32(f, "phandle", PHANDLE_GIC);
	fdt_end_node(f);

	fdt_begin_node(f, "apb-pclk");
	fdt_prop_str(f, "compatible", "fixed-clock");
	fdt_prop_u32(f, "#clock-cells", 0);
	fdt_prop_u32(f, "clock-frequency", UART_CLOCK_HZ);
	fdt_prop_str(f, "clock-output-names", "clk24mhz");
	fdt_prop_u32(f, "phandle", PHANDLE_CLK);
	fdt_end_node(f);

	snprintf(node, sizeof(node), "pl011@%llx",
	    (unsigned long long)ARM64_UART_BASE);
	fdt_begin_node(f, node);
	fdt_prop_strs(f, "compatible", uart_compat, 2);
	cells[0] = (uint32_t)(ARM64_UART_BASE >> 32);
	cells[1] = (uint32_t)ARM64_UART_BASE;
	cells[2] = 0;
	cells[3] = (uint32_t)ARM64_UART_SIZE;
	fdt_prop_cells(f, "reg", cells, 4);
	cells[0] = GIC_SPI; cells[1] = ARM64_UART_SPI; cells[2] = IRQ_TYPE_LEVEL_HIGH;
	fdt_prop_cells(f, "interrupts", cells, 3);
	cells[0] = PHANDLE_CLK; cells[1] = PHANDLE_CLK;
	fdt_prop_cells(f, "clocks", cells, 2);
	fdt_prop_strs(f, "clock-names", uart_clocks, 2);
	fdt_end_node(f);

	fdt_end_node(f);
	len = fdt_finish(f, blob);
	fdt_free(f);
	return len;
}

/* ---- process ------------------------------------------------------------ */

static void
remove_pidfile(void)
{
	if (pidfile != NULL)
		unlink(pidfile);
}

static int
setup_pidfile(void)
{
	char buf[32];
	int fd, n;

	if (pidfile == NULL)
		return 0;
	fd = open(pidfile, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (fd < 0) {
		perror("hyperkit: pidfile");
		return -1;
	}
	n = snprintf(buf, sizeof(buf), "%d", getpid());
	if (write(fd, buf, (size_t)n) != n) {
		perror("hyperkit: pidfile");
		close(fd);
		return -1;
	}
	close(fd);
	return 0;
}

static void
vm_exit(int code)
{
	remove_pidfile();
	exit(code);
}

static void __attribute__((noreturn))
usage(int code)
{
	fprintf(stderr,
	    "Usage: %s [-ehv] [-c vcpus] [-F <pidfile>] [-l com1,stdio]\n"
	    "       %*s [-m mem] -f kexec,<kernel>[,<initrd>][,<cmdline>]\n"
	    "       -c: # cpus (default 1, at most %d)\n"
	    "       -e: exit on unhandled MMIO access\n"
	    "       -f: firmware; arm64 supports kexec of a Linux Image\n"
	    "       -F: pidfile\n"
	    "       -h: help\n"
	    "       -l: console; the PL011 UART is always on stdio\n"
	    "       -m: memory size in MB, may be suffixed with one of K, M, G or T\n"
	    "       -v: show build version\n"
	    "       x86 options -A -H -P -u -w -W -x -Y and -U are accepted and "
	    "ignored.\n",
	    progname, (int)strlen(progname), "", ARM64_MAX_VCPUS);
	exit(code);
}

static int
parse_memsize(const char *opt, size_t *ret)
{
	char *end;
	unsigned long long n;
	unsigned shift = 20;

	errno = 0;
	n = strtoull(opt, &end, 0);
	if (errno != 0 || end == opt)
		return -1;
	switch (*end) {
	case '\0': break;
	case 'k': case 'K': shift = 10; end++; break;
	case 'm': case 'M': shift = 20; end++; break;
	case 'g': case 'G': shift = 30; end++; break;
	case 't': case 'T': shift = 40; end++; break;
	default: return -1;
	}
	if ((*end != '\0' && *end != 'b' && *end != 'B') || n > (~0ULL >> shift))
		return -1;
	*ret = (size_t)(n << shift);
	return 0;
}

/* -f kexec,kernel[,initrd][,cmdline]; the cmdline may contain commas. */
static int
parse_firmware(const char *opt, char **kernel, char **initrd, char **cmdline)
{
	char *fw = strdup(opt), *p, *fields[3] = { NULL, NULL, NULL };
	int i;

	if (fw == NULL || strncmp(fw, "kexec,", 6) != 0) {
		fprintf(stderr, "hyperkit: arm64 supports only "
		    "-f kexec,<kernel>[,<initrd>][,<cmdline>]\n");
		return -1;
	}
	p = fw + 6;
	for (i = 0; i < 3 && p != NULL; i++) {
		fields[i] = p;
		if (i < 2 && (p = strchr(p, ',')) != NULL)
			*p++ = '\0';
		else
			p = NULL;
	}
	*kernel = fields[0] && *fields[0] ? fields[0] : NULL;
	*initrd = fields[1] && *fields[1] ? fields[1] : NULL;
	*cmdline = fields[2] && *fields[2] ? fields[2] : NULL;
	if (*kernel == NULL) {
		fprintf(stderr, "hyperkit: -f kexec needs a kernel\n");
		return -1;
	}
	return 0;
}

int
main(int argc, char *argv[])
{
	char *kernel = NULL, *initrd = NULL, *cmdline = NULL;
	size_t memsize = MB(256), dtb_len;
	struct arm64_boot boot;
	void *dtb;
	int c, i;

	progname = strrchr(argv[0], '/') ? strrchr(argv[0], '/') + 1 : argv[0];

	while ((c = getopt(argc, argv, "AeHPuwWxYc:f:F:g:l:m:p:s:U:Mhv")) != -1) {
		switch (c) {
		case 'A': case 'H': case 'P': case 'u': case 'w': case 'W':
		case 'x': case 'Y': case 'U':
			break;
		case 'c':
			ncpus = atoi(optarg);
			if (ncpus < 1 || ncpus > ARM64_MAX_VCPUS) {
				fprintf(stderr, "hyperkit: -c must be 1-%d\n",
				    ARM64_MAX_VCPUS);
				exit(1);
			}
			break;
		case 'e':
			exit_on_unhandled = true;
			break;
		case 'f':
			if (parse_firmware(optarg, &kernel, &initrd, &cmdline))
				exit(1);
			break;
		case 'F':
			pidfile = optarg;
			break;
		case 'l':
			if (strcmp(optarg, "com1,stdio") != 0) {
				fprintf(stderr, "hyperkit: arm64 supports only "
				    "-l com1,stdio (the PL011 console)\n");
				exit(1);
			}
			break;
		case 'm':
			if (parse_memsize(optarg, &memsize)) {
				fprintf(stderr, "hyperkit: invalid memsize '%s'\n",
				    optarg);
				exit(1);
			}
			break;
		case 'g': case 'p': case 's': case 'M':
			fprintf(stderr, "hyperkit: -%c is not supported on arm64 "
			    "yet\n", c);
			exit(1);
		case 'v':
			fprintf(stderr, "%s: %s (arm64)\n", progname, VERSION);
			exit(0);
		case 'h':
			usage(0);
		default:
			usage(1);
		}
	}
	if (optind != argc || kernel == NULL)
		usage(1);

	/* RAM is mapped in 2 MiB units; the DTB takes the last 2 MiB. */
	memsize = (memsize + MB(2) - 1) & ~(MB(2) - 1);
	if (memsize < MB(64)) {
		fprintf(stderr, "hyperkit: at least 64M of memory is needed\n");
		exit(1);
	}

	mach_timebase_info(&timebase);
	if (arm64_vm_create(memsize, ncpus))
		exit(1);
	if (__builtin_available(macOS 15.0, *))
		hv_gic_get_intid(HV_GIC_INT_EL1_VIRTUAL_TIMER, &vtimer_intid);

	if (arm64_load_kernel(kernel, initrd, &boot))
		exit(1);
	dtb_len = build_dtb(&boot, cmdline, &dtb);
	if (dtb_len > boot.dtb_max)
		fatal("device tree too large (%zu bytes)", dtb_len);
	memcpy(arm64_gpa2hva(boot.dtb_addr, dtb_len), dtb, dtb_len);
	free(dtb);

	if (setup_pidfile() || pl011_init(uart_irq))
		vm_exit(1);

	for (i = 0; i < ncpus; i++) {
		vcpus[i].id = i;
		vcpus[i].power = CPU_OFF;
		if (pthread_create(&vcpus[i].thread, NULL, vcpu_thread,
		    &vcpus[i]) != 0)
			fatal("cannot create vCPU thread");
	}

	/* The GIC topology is fixed once a vCPU runs, so create them all first. */
	pthread_mutex_lock(&vm_lock);
	while (vcpus_created < ncpus)
		pthread_cond_wait(&vm_cond, &vm_lock);
	vcpus[0].entry = boot.entry;
	vcpus[0].context = boot.dtb_addr;
	vcpus[0].power = CPU_ON_PENDING;
	pthread_cond_broadcast(&vm_cond);
	pthread_mutex_unlock(&vm_lock);

	pthread_join(vcpus[0].thread, NULL);
	vm_exit(0);
}
