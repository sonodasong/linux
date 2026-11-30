// SPDX-License-Identifier: GPL-2.0
/*
 * TXMCU TX-3C: S3C44B0X (ARM7TDMI, no MMU) at 60 MHz from a 10 MHz crystal,
 * 8 MB SDRAM, 2 MB NOR (SST39VF1601), 16 MB NAND (K9F2808U0C), RTL8019AS.
 * U-Boot sets up clock and memory and boots this with ATAGs; the exception
 * vectors at 0 (NOR) forward to the start of SDRAM.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <asm/mach/arch.h>
#include <asm/mach-types.h>

#include "common.h"
#include "s3c44b0x.h"

#define TX3C_XTAL	10000000

static void __init tx3c_init_time(void)
{
	s3c44b0x_init_time(TX3C_XTAL);
}

static void __init tx3c_init(void)
{
	s3c44b0x_add_uart(0);
}

MACHINE_START(TX3C, "TXMCU TX-3C")
	.atag_offset	= 0x100,
	.init_early	= s3c44b0x_cache_init,
	.init_irq	= s3c44b0x_init_irq,
	.init_time	= tx3c_init_time,
	.init_machine	= tx3c_init,
	.restart	= s3c44b0x_restart,
MACHINE_END
