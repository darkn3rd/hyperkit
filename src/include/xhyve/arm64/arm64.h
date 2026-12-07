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

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <Hypervisor/Hypervisor.h>

/*
 * Guest physical memory map. It loosely follows QEMU's "virt" board so that
 * guest kernels built for it need no special support.
 */
#define ARM64_GIC_BASE		0x08000000ULL	/* distributor, then redistributors */
#define ARM64_GIC_LIMIT		0x0c000000ULL	/* redistributor region is 32 MiB */
#define ARM64_UART_BASE		0x0c000000ULL
#define ARM64_UART_SIZE		0x00001000ULL
#define ARM64_UART_SPI		1u		/* GIC SPI n is INTID 32 + n */
#define ARM64_RAM_BASE		0x40000000ULL

#define ARM64_MAX_VCPUS		16
#define ARM64_GIC_SPI_INTID(spi) (32u + (spi))

#define MB(x)			((uint64_t)(x) << 20)

struct arm64_gic_layout {
	uint64_t dist_base;
	uint64_t dist_size;
	uint64_t redist_base;
	uint64_t redist_size;	/* size of one vCPU's redistributor frame */
	uint32_t spi_base;
	uint32_t spi_count;
};

/* vmm/arm64/vmm_arm64.c: VM, guest memory and the in-kernel GICv3 */
int arm64_vm_create(size_t memsize, int ncpus);
void *arm64_gpa2hva(uint64_t gpa, size_t len);
size_t arm64_mem_size(void);
const struct arm64_gic_layout *arm64_gic(void);
int arm64_set_spi(uint32_t spi, bool level);

/* arm64/boot.c: arm64 Linux "Image" loader */
struct arm64_boot {
	uint64_t entry;
	uint64_t initrd_start;	/* 0 if no initrd */
	uint64_t initrd_end;
	uint64_t dtb_addr;
	size_t dtb_max;
};
int arm64_load_kernel(const char *kernel, const char *initrd,
    struct arm64_boot *boot);

/* arm64/fdt.c: flattened device tree writer */
struct fdt;
struct fdt *fdt_create(void);
void fdt_begin_node(struct fdt *fdt, const char *name);
void fdt_end_node(struct fdt *fdt);
void fdt_prop(struct fdt *fdt, const char *name, const void *data, size_t len);
void fdt_prop_empty(struct fdt *fdt, const char *name);
void fdt_prop_u32(struct fdt *fdt, const char *name, uint32_t val);
void fdt_prop_u64(struct fdt *fdt, const char *name, uint64_t val);
void fdt_prop_cells(struct fdt *fdt, const char *name, const uint32_t *cells,
    size_t ncells);
void fdt_prop_str(struct fdt *fdt, const char *name, const char *str);
void fdt_prop_strs(struct fdt *fdt, const char *name, const char *const *strs,
    size_t nstrs);
size_t fdt_finish(struct fdt *fdt, void **blob);
void fdt_free(struct fdt *fdt);

/* arm64/pl011.c: PL011 UART on stdio */
typedef void (*pl011_irq_fn)(bool level);
int pl011_init(pl011_irq_fn set_irq);
uint32_t pl011_read(uint64_t offset);
void pl011_write(uint64_t offset, uint32_t value);
