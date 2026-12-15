/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NVMEVIRT_HAFTL_H
#define _NVMEVIRT_HAFTL_H

#include "leaftl.h"

extern const struct nvmev_ftl_ops nvmev_haftl_ops;

static inline bool nvmev_ftl_uses_lea_groups(const struct nvmev_ftl_ops *ops)
{
	return ops == &nvmev_leaftl_ops || ops == &nvmev_haftl_ops;
}

#endif
