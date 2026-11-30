/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Realtek RTL8019AS on a CPU bus (drivers/net/ethernet/8390/rtl8019.c)
 */

#ifndef __LINUX_PLATFORM_DATA_RTL8019_H
#define __LINUX_PLATFORM_DATA_RTL8019_H

#include <linux/if_ether.h>

struct rtl8019_platform_data {
	unsigned int	reg_shift;		/* registers 1 << reg_shift apart */
	u8		mac_addr[ETH_ALEN];	/* used when valid */
};

#endif
