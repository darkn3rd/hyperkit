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
 * VM-wide state for the arm64 backend: the Hypervisor.framework VM, guest
 * RAM and the in-kernel GICv3 that macOS 15 and later provide.
 */

#include <stdio.h>
#include <sys/mman.h>
#include <os/object.h>
#include <xhyve/arm64/arm64.h>

static void *guest_mem;
static size_t guest_mem_size;
static struct arm64_gic_layout gic;

static uint64_t
align_up(uint64_t v, uint64_t a)
{
	return (v + a - 1) & ~(a - 1);
}

static int
hv_check(hv_return_t r, const char *what)
{
	if (r == HV_SUCCESS)
		return 0;
	fprintf(stderr, "hyperkit: %s failed: %#x%s\n", what, (unsigned)r,
	    r == HV_DENIED ?
	    " (is the binary signed with com.apple.security.hypervisor?)" : "");
	return -1;
}

static int
gic_setup(int ncpus)
{
	size_t dist_size, dist_align, redist_size, redist_align, redist_region;
	hv_gic_config_t cfg;
	hv_return_t r;

	if (__builtin_available(macOS 15.0, *)) {
		if (hv_check(hv_gic_get_distributor_size(&dist_size),
		        "hv_gic_get_distributor_size") ||
		    hv_check(hv_gic_get_distributor_base_alignment(&dist_align),
		        "hv_gic_get_distributor_base_alignment") ||
		    hv_check(hv_gic_get_redistributor_size(&redist_size),
		        "hv_gic_get_redistributor_size") ||
		    hv_check(hv_gic_get_redistributor_base_alignment(&redist_align),
		        "hv_gic_get_redistributor_base_alignment") ||
		    hv_check(hv_gic_get_redistributor_region_size(&redist_region),
		        "hv_gic_get_redistributor_region_size") ||
		    hv_check(hv_gic_get_spi_interrupt_range(&gic.spi_base,
		        &gic.spi_count), "hv_gic_get_spi_interrupt_range"))
			return -1;

		gic.dist_base = align_up(ARM64_GIC_BASE, dist_align);
		gic.dist_size = dist_size;
		gic.redist_base = align_up(gic.dist_base + dist_size, redist_align);
		gic.redist_size = redist_size;

		if ((uint64_t)ncpus * redist_size > redist_region ||
		    gic.redist_base + redist_region > ARM64_GIC_LIMIT) {
			fprintf(stderr, "hyperkit: GIC layout does not fit "
			    "(dist %#zx, redist region %#zx, %d vCPUs)\n",
			    dist_size, redist_region, ncpus);
			return -1;
		}
		if (ARM64_GIC_SPI_INTID(ARM64_UART_SPI) < gic.spi_base ||
		    ARM64_GIC_SPI_INTID(ARM64_UART_SPI) >=
		    gic.spi_base + gic.spi_count) {
			fprintf(stderr, "hyperkit: GIC SPI range %u+%u is "
			    "unusable\n", gic.spi_base, gic.spi_count);
			return -1;
		}

		cfg = hv_gic_config_create();
		r = hv_gic_config_set_distributor_base(cfg, gic.dist_base);
		if (r == HV_SUCCESS)
			r = hv_gic_config_set_redistributor_base(cfg,
			    gic.redist_base);
		if (r == HV_SUCCESS)
			r = hv_gic_create(cfg);
		os_release(cfg);
		return hv_check(r, "hv_gic_create");
	}

	fprintf(stderr, "hyperkit: arm64 guests need macOS 15 or later "
	    "(in-kernel GICv3)\n");
	return -1;
}

int
arm64_vm_create(size_t memsize, int ncpus)
{
	hv_return_t r;

	if (ncpus < 1 || ncpus > ARM64_MAX_VCPUS) {
		fprintf(stderr, "hyperkit: vCPU count must be 1-%d\n",
		    ARM64_MAX_VCPUS);
		return -1;
	}

	r = hv_vm_create(NULL);
	if (hv_check(r, "hv_vm_create"))
		return -1;

	/* The GIC must exist before any vCPU is created. */
	if (gic_setup(ncpus))
		return -1;

	guest_mem = mmap(NULL, memsize, PROT_READ | PROT_WRITE,
	    MAP_ANON | MAP_PRIVATE, -1, 0);
	if (guest_mem == MAP_FAILED) {
		perror("hyperkit: guest memory");
		return -1;
	}
	r = hv_vm_map(guest_mem, ARM64_RAM_BASE, memsize,
	    HV_MEMORY_READ | HV_MEMORY_WRITE | HV_MEMORY_EXEC);
	if (hv_check(r, "hv_vm_map"))
		return -1;
	guest_mem_size = memsize;
	return 0;
}

void *
arm64_gpa2hva(uint64_t gpa, size_t len)
{
	if (gpa < ARM64_RAM_BASE || len > guest_mem_size ||
	    gpa - ARM64_RAM_BASE > guest_mem_size - len)
		return NULL;
	return (uint8_t *)guest_mem + (gpa - ARM64_RAM_BASE);
}

size_t
arm64_mem_size(void)
{
	return guest_mem_size;
}

const struct arm64_gic_layout *
arm64_gic(void)
{
	return &gic;
}

int
arm64_set_spi(uint32_t spi, bool level)
{
	if (__builtin_available(macOS 15.0, *))
		return hv_check(hv_gic_set_spi(ARM64_GIC_SPI_INTID(spi), level),
		    "hv_gic_set_spi");
	return -1;
}
