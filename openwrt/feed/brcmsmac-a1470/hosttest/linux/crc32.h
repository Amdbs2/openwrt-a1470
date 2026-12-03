/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Shim for hosttest/amsdu.c: crc32_le as in lib/crc32 (reflected, 0xEDB88320) */
#ifndef HOSTTEST_LINUX_CRC32_H
#define HOSTTEST_LINUX_CRC32_H
#include <linux/kernel.h>

static inline u32 crc32_le(u32 crc, const u8 *p, size_t len)
{
	int k;

	while (len--) {
		crc ^= *p++;
		for (k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xedb88320u & -(crc & 1));
	}
	return crc;
}
#endif
