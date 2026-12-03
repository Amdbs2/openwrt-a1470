// SPDX-License-Identifier: GPL-2.0-only
/*
 * Report-only UBSan handlers for one module built with -fsanitize while the
 * kernel is not (CONFIG_UBSAN off: on 6.18 it would instrument the whole
 * kernel, too big for the flash of the A1470). Same ABI as lib/ubsan.c.
 *
 * Each site is reported once (bit 31 of its line, as lib/ubsan.c), with a
 * stack trace; execution goes on. Counts: /sys/module/a1470_ubsan/parameters/
 * (reports: all events; sites: sites reported).
 */
#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/printk.h>
#include <linux/types.h>

struct type_descriptor {
	u16 type_kind;
	u16 type_info;
	char type_name[];
};

struct source_location {
	const char *file_name;
	union {
		unsigned long reported;
		struct {
			u32 line;
			u32 column;
		};
	};
};

struct out_of_bounds_data {
	struct source_location location;
	struct type_descriptor *array_type;
	struct type_descriptor *index_type;
};

struct shift_out_of_bounds_data {
	struct source_location location;
	struct type_descriptor *lhs_type;
	struct type_descriptor *rhs_type;
};

struct invalid_value_data {
	struct source_location location;
	struct type_descriptor *type;
};

struct overflow_data {
	struct source_location location;
	struct type_descriptor *type;
};

void __ubsan_handle_out_of_bounds(void *_data, void *index);
void __ubsan_handle_shift_out_of_bounds(void *_data, void *lhs, void *rhs);
void __ubsan_handle_load_invalid_value(void *_data, void *val);
void __ubsan_handle_divrem_overflow(void *_data, void *lhs, void *rhs);

#define REPORTED_BIT	31
#define LINE_MASK	(~(1U << REPORTED_BIT))
#define TYPE_KIND_INT	0

static atomic_t reports = ATOMIC_INIT(0);
static atomic_t sites = ATOMIC_INIT(0);

static int get_atomic(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%d\n", atomic_read((atomic_t *)kp->arg));
}

static const struct kernel_param_ops atomic_ro_ops = { .get = get_atomic };
module_param_cb(reports, &atomic_ro_ops, &reports, 0444);
MODULE_PARM_DESC(reports, "UBSan events seen (all sites, all times)");
module_param_cb(sites, &atomic_ro_ops, &sites, 0444);
MODULE_PARM_DESC(sites, "UBSan sites reported (once each)");

/* true the first time a site is seen */
static bool first_time(struct source_location *loc)
{
	atomic_inc(&reports);
	if (test_and_set_bit(REPORTED_BIT, &loc->reported))
		return false;
	atomic_inc(&sites);
	return true;
}

static unsigned int type_bits(const struct type_descriptor *t)
{
	return 1U << (t->type_info >> 1);
}

/* value of an integer operand as the compiler passes it (inline or pointer) */
static void fmt_val(char *s, size_t n, const struct type_descriptor *t,
		    void *v)
{
	bool sgn = t->type_info & 1;
	unsigned int bits = type_bits(t);
	u64 u;

	if (t->type_kind != TYPE_KIND_INT || bits > 64) {
		scnprintf(s, n, "<%s>", t->type_name);
		return;
	}
	if (bits <= BITS_PER_LONG)
		u = (unsigned long)v;
	else
		u = *(u64 *)v;
	if (sgn) {
		unsigned int sh = 64 - bits;
		s64 x = (s64)(u << sh) >> sh;

		scnprintf(s, n, "%lld", x);
	} else {
		if (bits < 64)
			u &= (1ULL << bits) - 1;
		scnprintf(s, n, "%llu", u);
	}
}

static void report(struct source_location *loc, const char *what)
{
	pr_warn("a1470-ubsan: %s at %s:%u:%u\n", what, loc->file_name,
		loc->line & LINE_MASK, loc->column);
	dump_stack();
}

void __ubsan_handle_out_of_bounds(void *_data, void *index)
{
	struct out_of_bounds_data *d = _data;
	char i[32], w[96];

	if (!first_time(&d->location))
		return;
	fmt_val(i, sizeof(i), d->index_type, index);
	scnprintf(w, sizeof(w), "index %s out of range for type '%s'", i,
		  d->array_type->type_name);
	report(&d->location, w);
}
EXPORT_SYMBOL_GPL(__ubsan_handle_out_of_bounds);

void __ubsan_handle_shift_out_of_bounds(void *_data, void *lhs, void *rhs)
{
	struct shift_out_of_bounds_data *d = _data;
	char l[32], r[32], w[128];

	if (!first_time(&d->location))
		return;
	fmt_val(l, sizeof(l), d->lhs_type, lhs);
	fmt_val(r, sizeof(r), d->rhs_type, rhs);
	scnprintf(w, sizeof(w), "shift %s << or >> %s out of bounds ('%s' by '%s')",
		  l, r, d->lhs_type->type_name, d->rhs_type->type_name);
	report(&d->location, w);
}
EXPORT_SYMBOL_GPL(__ubsan_handle_shift_out_of_bounds);

void __ubsan_handle_load_invalid_value(void *_data, void *val)
{
	struct invalid_value_data *d = _data;
	char v[32], w[96];

	if (!first_time(&d->location))
		return;
	fmt_val(v, sizeof(v), d->type, val);
	scnprintf(w, sizeof(w), "load of value %s, invalid for type '%s'", v,
		  d->type->type_name);
	report(&d->location, w);
}
EXPORT_SYMBOL_GPL(__ubsan_handle_load_invalid_value);

void __ubsan_handle_divrem_overflow(void *_data, void *lhs, void *rhs)
{
	struct overflow_data *d = _data;
	char l[32], r[32], w[96];

	if (!first_time(&d->location))
		return;
	fmt_val(l, sizeof(l), d->type, lhs);
	fmt_val(r, sizeof(r), d->type, rhs);
	scnprintf(w, sizeof(w), "division %s / %s overflow or by zero ('%s')",
		  l, r, d->type->type_name);
	report(&d->location, w);
}
EXPORT_SYMBOL_GPL(__ubsan_handle_divrem_overflow);

static int __init a1470_ubsan_init(void)
{
	pr_info("a1470-ubsan: report-only handlers ready\n");
	return 0;
}
module_init(a1470_ubsan_init);

MODULE_DESCRIPTION("Report-only UBSan handlers for one instrumented module");
MODULE_LICENSE("GPL");
