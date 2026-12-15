/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef LEARNEDFTL_USER_TEST
#include <linux/minmax.h>
#include <linux/limits.h>
#endif
#include "learnedftl_model.h"

static u32 bits(float f)
{
	union { float f; u32 u; } bits = { .f = f };

	return bits.u;
}

static float real(u32 u)
{
	union { float f; u32 u; } bits = { .u = u };

	return bits.f;
}

static bool round_prediction(float value, u32 *out)
{
	u32 n;

	/* The comparison also rejects NaN and infinity. */
	if (!(value >= 0.0f && value < 4294967296.0f))
		return false;
	n = (u32)value;
	*out = n + (value - (float)n >= 0.5f);
	return *out >= n;
}

void lftl_fit(struct lftl_model *m, const struct lftl_move *s, u32 n, u8 *eligible)
{
	u32 j, lo = 0, width = n / LFTL_SEGMENTS;

	m->trained = false;
	m->lpn = s[0].index;
	m->vppn = s[0].vppn;
	for (j = 0; j < n; j++) {
		if (s[j].vppn < m->vppn || s[j].vppn - m->vppn > U32_MAX)
			return;
	}
	for (j = 0; j < LFTL_SEGMENTS; j++) {
		u32 hi = min((j + 1) * width, n - 1), k;
		u32 count = hi - lo - 1;
		float xx = 0, xsum = 0, xy = 0, ysum = 0, den, w, b;
		struct lftl_segment *seg = &m->seg[j];

		for (k = lo; k < hi - 1; k++) {
			u64 x = s[k].index - m->lpn, y = s[k].vppn - m->vppn;

			xx += x * x;
			xsum += x;
			xy += x * y;
			ysum += y;
		}
		den = xx * count - xsum * xsum;
		if (!(den > 0.0f))
			return;
		w = (xy * count - xsum * ysum) / den;
		b = (xx * ysum - xsum * xy) / den;
		seg->w = bits(w);
		seg->b = bits(b);
		seg->last = s[hi - 1].index - m->lpn;
		seg->correct = 0;
		for (k = lo; k < hi; k++) {
			u32 y;
			float x = s[k].index - m->lpn;

			if (round_prediction(w * x + b, &y) && y < 512) {
				eligible[s[k].index] = y == s[k].vppn - m->vppn;
				seg->correct += eligible[s[k].index];
			}
		}
		lo = hi;
	}
	m->trained = true;
}

bool lftl_predict(const struct lftl_model *m, u64 lpn, u64 *vppn)
{
	u64 delta;
	u32 j, y;

	if (!m->trained || lpn < m->lpn)
		return false;
	delta = lpn - m->lpn;
	for (j = 0; j < LFTL_SEGMENTS; j++) {
		const struct lftl_segment *seg = &m->seg[j];

		if (delta > seg->last)
			continue;
		if (!round_prediction(real(seg->w) * (float)delta + real(seg->b), &y) ||
		    m->vppn > U64_MAX - y)
			return false;
		*vppn = m->vppn + y;
		return true;
	}
	return false;
}
