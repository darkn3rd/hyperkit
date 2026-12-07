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
 * Minimal flattened device tree (DTB, version 17) writer. Nodes and
 * properties are emitted in order; there is no editing after the fact.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <libkern/OSByteOrder.h>
#include <xhyve/arm64/arm64.h>

#define FDT_MAGIC	0xd00dfeedu
#define FDT_BEGIN_NODE	0x1u
#define FDT_END_NODE	0x2u
#define FDT_PROP	0x3u
#define FDT_END		0x9u
#define FDT_HDR_SIZE	40u
#define FDT_RSV_SIZE	16u	/* one terminating reserve-map entry */

struct buf {
	uint8_t *p;
	size_t len;
	size_t cap;
};

struct fdt {
	struct buf dt;
	struct buf strings;
	int depth;
};

static void
buf_put(struct buf *b, const void *data, size_t len)
{
	if (b->len + len > b->cap) {
		size_t cap = b->cap ? b->cap : 1024;
		while (cap < b->len + len)
			cap *= 2;
		b->p = realloc(b->p, cap);
		if (b->p == NULL)
			abort();
		b->cap = cap;
	}
	memcpy(b->p + b->len, data, len);
	b->len += len;
}

static void
buf_pad4(struct buf *b)
{
	static const uint8_t zero[4] = { 0, 0, 0, 0 };

	buf_put(b, zero, (4 - (b->len & 3)) & 3);
}

static void
buf_be32(struct buf *b, uint32_t v)
{
	uint32_t be = OSSwapHostToBigInt32(v);

	buf_put(b, &be, sizeof(be));
}

static uint32_t
string_offset(struct fdt *fdt, const char *name)
{
	size_t n = strlen(name) + 1, off = 0;

	while (off < fdt->strings.len) {
		const char *s = (const char *)fdt->strings.p + off;
		size_t sl = strlen(s) + 1;
		if (sl == n && memcmp(s, name, n) == 0)
			return (uint32_t)off;
		off += sl;
	}
	off = fdt->strings.len;
	buf_put(&fdt->strings, name, n);
	return (uint32_t)off;
}

struct fdt *
fdt_create(void)
{
	struct fdt *fdt = calloc(1, sizeof(*fdt));

	if (fdt == NULL)
		abort();
	return fdt;
}

void
fdt_begin_node(struct fdt *fdt, const char *name)
{
	buf_be32(&fdt->dt, FDT_BEGIN_NODE);
	buf_put(&fdt->dt, name, strlen(name) + 1);
	buf_pad4(&fdt->dt);
	fdt->depth++;
}

void
fdt_end_node(struct fdt *fdt)
{
	buf_be32(&fdt->dt, FDT_END_NODE);
	fdt->depth--;
}

void
fdt_prop(struct fdt *fdt, const char *name, const void *data, size_t len)
{
	buf_be32(&fdt->dt, FDT_PROP);
	buf_be32(&fdt->dt, (uint32_t)len);
	buf_be32(&fdt->dt, string_offset(fdt, name));
	buf_put(&fdt->dt, data, len);
	buf_pad4(&fdt->dt);
}

void
fdt_prop_empty(struct fdt *fdt, const char *name)
{
	fdt_prop(fdt, name, NULL, 0);
}

void
fdt_prop_u32(struct fdt *fdt, const char *name, uint32_t val)
{
	fdt_prop_cells(fdt, name, &val, 1);
}

void
fdt_prop_u64(struct fdt *fdt, const char *name, uint64_t val)
{
	uint32_t cells[2] = { (uint32_t)(val >> 32), (uint32_t)val };

	fdt_prop_cells(fdt, name, cells, 2);
}

void
fdt_prop_cells(struct fdt *fdt, const char *name, const uint32_t *cells,
    size_t ncells)
{
	uint32_t *be = calloc(ncells ? ncells : 1, sizeof(*be));
	size_t i;

	if (be == NULL)
		abort();
	for (i = 0; i < ncells; i++)
		be[i] = OSSwapHostToBigInt32(cells[i]);
	fdt_prop(fdt, name, be, ncells * sizeof(*be));
	free(be);
}

void
fdt_prop_str(struct fdt *fdt, const char *name, const char *str)
{
	fdt_prop(fdt, name, str, strlen(str) + 1);
}

void
fdt_prop_strs(struct fdt *fdt, const char *name, const char *const *strs,
    size_t nstrs)
{
	struct buf b = { NULL, 0, 0 };
	size_t i;

	for (i = 0; i < nstrs; i++)
		buf_put(&b, strs[i], strlen(strs[i]) + 1);
	fdt_prop(fdt, name, b.p, b.len);
	free(b.p);
}

size_t
fdt_finish(struct fdt *fdt, void **blob)
{
	struct buf out = { NULL, 0, 0 };
	uint8_t rsv[FDT_RSV_SIZE];
	uint32_t off_struct, off_strings, total;

	if (fdt->depth != 0) {
		fprintf(stderr, "hyperkit: unbalanced device tree nodes\n");
		abort();
	}
	buf_be32(&fdt->dt, FDT_END);

	off_struct = FDT_HDR_SIZE + FDT_RSV_SIZE;
	off_strings = off_struct + (uint32_t)fdt->dt.len;
	total = off_strings + (uint32_t)fdt->strings.len;

	buf_be32(&out, FDT_MAGIC);
	buf_be32(&out, total);
	buf_be32(&out, off_struct);
	buf_be32(&out, off_strings);
	buf_be32(&out, FDT_HDR_SIZE);		/* off_mem_rsvmap */
	buf_be32(&out, 17);			/* version */
	buf_be32(&out, 16);			/* last_comp_version */
	buf_be32(&out, 0);			/* boot_cpuid_phys */
	buf_be32(&out, (uint32_t)fdt->strings.len);
	buf_be32(&out, (uint32_t)fdt->dt.len);
	memset(rsv, 0, sizeof(rsv));
	buf_put(&out, rsv, sizeof(rsv));
	buf_put(&out, fdt->dt.p, fdt->dt.len);
	buf_put(&out, fdt->strings.p, fdt->strings.len);

	*blob = out.p;
	return out.len;
}

void
fdt_free(struct fdt *fdt)
{
	free(fdt->dt.p);
	free(fdt->strings.p);
	free(fdt);
}
