/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_REGULATOR_BCM15602_EASEL_H
#define __LINUX_REGULATOR_BCM15602_EASEL_H

#if IS_ENABLED(CONFIG_REGULATOR_BCM15602_EASEL)
int bcm15602_easel_power_on_ext(void);
void bcm15602_easel_power_off_ext(void);
int bcm15602_easel_release_ddr_pads(void);
#else
static inline int bcm15602_easel_power_on_ext(void) { return -ENODEV; }
static inline void bcm15602_easel_power_off_ext(void) { }
#endif

#endif
