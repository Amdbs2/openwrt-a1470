/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Shim for hosttest/rxstat.c and iqrx.c: the 64-bit divisions of linux/math64.h */
#ifndef HOSTTEST_LINUX_MATH64_H
#define HOSTTEST_LINUX_MATH64_H
#include "kernel.h"
static inline u64 div_u64(u64 a, u32 b) { return a / b; }
static inline u64 div64_u64(u64 a, u64 b) { return a / b; }
static inline s64 div64_s64(s64 a, s64 b) { return a / b; }
#endif
