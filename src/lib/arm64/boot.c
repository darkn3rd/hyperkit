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
 * Loads an arm64 Linux kernel following Documentation/arch/arm64/booting.rst:
 * the kernel goes at a 2 MiB aligned base plus text_offset, the initrd after
 * it, and the device tree in the last 2 MiB of RAM.
 *
 * Accepted kernel formats: a raw Image, a gzip-compressed Image
 * ("vmlinuz"), and an EFI zboot image whose payload is gzip-compressed.
 */

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <libkern/OSByteOrder.h>
#include <zlib.h>
#include <xhyve/arm64/arm64.h>

#define ARM64_IMAGE_MAGIC	0x644d5241u	/* "ARM\x64" */
#define ARM64_IMAGE_MAGIC_OFF	0x38
#define ZBOOT_MAGIC		"zimg"
#define DTB_REGION		MB(2)

struct image {
	uint8_t *data;
	size_t len;
};

static uint64_t
align_up(uint64_t v, uint64_t a)
{
	return (v + a - 1) & ~(a - 1);
}

static int
read_file(const char *path, struct image *img)
{
	struct stat st;
	ssize_t n;
	size_t off = 0;
	int fd;

	fd = open(path, O_RDONLY);
	if (fd < 0 || fstat(fd, &st) < 0) {
		fprintf(stderr, "hyperkit: %s: ", path);
		perror(NULL);
		if (fd >= 0)
			close(fd);
		return -1;
	}
	img->len = (size_t)st.st_size;
	img->data = malloc(img->len ? img->len : 1);
	if (img->data == NULL) {
		close(fd);
		return -1;
	}
	while (off < img->len) {
		n = read(fd, img->data + off, img->len - off);
		if (n <= 0) {
			fprintf(stderr, "hyperkit: short read on %s\n", path);
			close(fd);
			free(img->data);
			return -1;
		}
		off += (size_t)n;
	}
	close(fd);
	return 0;
}

static int
gunzip(const uint8_t *src, size_t len, struct image *out)
{
	z_stream zs;
	size_t cap = len * 4;
	int r;

	memset(&zs, 0, sizeof(zs));
	if (inflateInit2(&zs, 16 + MAX_WBITS) != Z_OK)
		return -1;
	out->data = malloc(cap);
	out->len = 0;
	if (out->data == NULL) {
		inflateEnd(&zs);
		return -1;
	}
	zs.next_in = (Bytef *)(uintptr_t)src;
	zs.avail_in = (uInt)len;
	do {
		if (out->len == cap) {
			cap *= 2;
			out->data = realloc(out->data, cap);
			if (out->data == NULL) {
				inflateEnd(&zs);
				return -1;
			}
		}
		zs.next_out = out->data + out->len;
		zs.avail_out = (uInt)(cap - out->len);
		r = inflate(&zs, Z_NO_FLUSH);
		out->len = cap - zs.avail_out;
	} while (r == Z_OK);
	inflateEnd(&zs);
	if (r != Z_STREAM_END) {
		fprintf(stderr, "hyperkit: kernel decompression failed (%d)\n", r);
		free(out->data);
		return -1;
	}
	return 0;
}

static uint32_t
le32(const uint8_t *p)
{
	return OSReadLittleInt32(p, 0);
}

static uint64_t
le64(const uint8_t *p)
{
	return OSReadLittleInt64(p, 0);
}

/* Turns whatever was read from disk into a raw arm64 Image. */
static int
unwrap_kernel(struct image *img)
{
	struct image raw;
	uint32_t off, size;

	if (img->len > 2 && img->data[0] == 0x1f && img->data[1] == 0x8b) {
		if (gunzip(img->data, img->len, &raw))
			return -1;
		free(img->data);
		*img = raw;
	} else if (img->len > 32 && memcmp(img->data, "MZ", 2) == 0 &&
	    memcmp(img->data + 4, ZBOOT_MAGIC, 4) == 0) {
		off = le32(img->data + 8);
		size = le32(img->data + 12);
		if (strncmp((const char *)img->data + 24, "gzip", 4) != 0) {
			fprintf(stderr, "hyperkit: EFI zboot kernel uses "
			    "unsupported compression '%.8s'\n",
			    (const char *)img->data + 24);
			return -1;
		}
		if ((uint64_t)off + size > img->len ||
		    gunzip(img->data + off, size, &raw))
			return -1;
		free(img->data);
		*img = raw;
	}

	if (img->len < 64 ||
	    le32(img->data + ARM64_IMAGE_MAGIC_OFF) != ARM64_IMAGE_MAGIC) {
		fprintf(stderr, "hyperkit: not an arm64 Linux Image\n");
		return -1;
	}
	return 0;
}

int
arm64_load_kernel(const char *kernel, const char *initrd,
    struct arm64_boot *boot)
{
	struct image k, rd;
	uint64_t text_offset, image_size, load, kend, ram_end;
	void *dst;

	memset(boot, 0, sizeof(*boot));
	ram_end = ARM64_RAM_BASE + arm64_mem_size();
	boot->dtb_addr = ram_end - DTB_REGION;
	boot->dtb_max = DTB_REGION;

	if (read_file(kernel, &k) || unwrap_kernel(&k))
		return -1;

	text_offset = le64(k.data + 8);
	image_size = le64(k.data + 16);
	if (image_size == 0) {
		/* Kernels before 3.17 leave these fields zero. */
		text_offset = 0x80000;
		image_size = k.len;
	}
	if (image_size < k.len)
		image_size = k.len;

	load = ARM64_RAM_BASE + text_offset;
	kend = align_up(load + image_size, MB(2));
	if (kend > boot->dtb_addr) {
		fprintf(stderr, "hyperkit: kernel does not fit in guest memory\n");
		free(k.data);
		return -1;
	}
	dst = arm64_gpa2hva(load, k.len);
	memcpy(dst, k.data, k.len);
	free(k.data);
	boot->entry = load;

	if (initrd != NULL) {
		if (read_file(initrd, &rd))
			return -1;
		boot->initrd_start = kend;
		boot->initrd_end = kend + rd.len;
		if (boot->initrd_end > boot->dtb_addr) {
			fprintf(stderr, "hyperkit: initrd does not fit in guest "
			    "memory\n");
			free(rd.data);
			return -1;
		}
		dst = arm64_gpa2hva(boot->initrd_start, rd.len);
		memcpy(dst, rd.data, rd.len);
		free(rd.data);
	}
	return 0;
}
