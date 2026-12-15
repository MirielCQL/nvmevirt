/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef NVMEV_LEARNEDFTL_MODEL_H
#define NVMEV_LEARNEDFTL_MODEL_H

#include <linux/types.h>

#define LFTL_SEGMENTS 8

struct lftl_segment {
	u32 w, b, last, correct;
};

struct lftl_model {
	u64 lpn, vppn;
	struct lftl_segment seg[LFTL_SEGMENTS];
	bool trained;
};

struct lftl_move {
	u64 index, vppn, read_done;
};

void lftl_fit(struct lftl_model *m, const struct lftl_move *samples, u32 n, u8 *eligible);
bool lftl_predict(const struct lftl_model *m, u64 lpn, u64 *vppn);

#endif
