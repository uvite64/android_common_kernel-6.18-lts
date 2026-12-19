/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6358/MT6366 ALSA SoC accessory detection (ACCDET) driver
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#ifndef _MT6358_ACCDET_H_
#define _MT6358_ACCDET_H_

#include <sound/soc.h>

#if IS_ENABLED(CONFIG_SND_SOC_MT6358_ACCDET)
int mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				     struct snd_soc_jack *jack);
#else
static inline int
mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				 struct snd_soc_jack *jack)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _MT6358_ACCDET_H_ */
