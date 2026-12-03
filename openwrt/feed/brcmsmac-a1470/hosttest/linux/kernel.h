/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Minimal shim to build ac_dfs.c and ac_radar_filt.c on the PC (hosttest/dfs.c) */
#ifndef HOSTTEST_LINUX_KERNEL_H
#define HOSTTEST_LINUX_KERNEL_H
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define GFP_KERNEL 0
#define kzalloc(n, f) calloc(1, n)
#define kfree free
#define kvcalloc(n, s, f) calloc(n, s)
#define kvfree free
#endif
