// SPDX-License-Identifier: GPL-2.0
/*
 * S3C44B0X: cache, restart, UARTs
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/serial_s3c.h>
#include <linux/sizes.h>
#include <asm/memory.h>
#include <asm/outercache.h>

#include "common.h"
#include "s3c44b0x.h"

#define SYSCFG_CM		GENMASK(2, 1)	/* 11: 8 KB cache */

#define WTCON_RESET_EN		BIT(0)
#define WTCON_EN		BIT(5)

/*
 * The 8 KB cache is unified and write-through: instructions and data stay
 * coherent, and what the CPU writes is in SDRAM at once. Only SDRAM is
 * cached: the non-cacheable area 0 covers everything below it. What a DMA
 * writes to SDRAM goes behind the cache's back, so it serves as the outer
 * cache: the DMA mapping invalidates a receive buffer through it (the
 * ARM7TDMI core has no cache, its own cache operations do nothing). The
 * LRU bits, which survive a reset, are cleared with the cache off.
 */
void __init s3c44b0x_cache_init(void)
{
	writel(readl(S3C44B0X_SYSCFG) & ~SYSCFG_CM, S3C44B0X_SYSCFG);
	writel((PHYS_OFFSET >> 12) << 16, S3C44B0X_NCACHBE0);
	writel(0, S3C44B0X_NCACHBE1);
	s3c44b0x_cache_inv_range(0, SZ_2K);	/* all sets */
	writel(SYSCFG_CM, S3C44B0X_SYSCFG);

	outer_cache.inv_range = s3c44b0x_cache_inv_range;
}

void s3c44b0x_restart(enum reboot_mode mode, const char *cmd)
{
	/* Prescaler 0, MCLK / 16: times out after one count */
	writel(0, S3C44B0X_WTCON);
	writel(1, S3C44B0X_WTDAT);
	writel(1, S3C44B0X_WTCNT);
	writel(WTCON_EN | WTCON_RESET_EN, S3C44B0X_WTCON);
}

/* 8N1, FIFOs, interrupts at level; baud clock 0 (MCLK) */
static struct s3c2410_uartcfg s3c44b0x_uartcfg[] = {
	{
		.hwport	= 0,
		.ucon	= 0x3c5,
		.ulcon	= 0x03,
		.ufcon	= 0x51,
		.clk_sel = S3C2410_UCON_CLKSEL0,
	}, {
		.hwport	= 1,
		.ucon	= 0x3c5,
		.ulcon	= 0x03,
		.ufcon	= 0x51,
		.clk_sel = S3C2410_UCON_CLKSEL0,
	},
};

void __init s3c44b0x_add_uart(int port)
{
	struct resource res[] = {
		DEFINE_RES_MEM(port ? S3C44B0X_UART1 : S3C44B0X_UART0, 0x30),
		DEFINE_RES_IRQ(port ? IRQ_URXD1 : IRQ_URXD0),
		DEFINE_RES_IRQ(port ? IRQ_UTXD1 : IRQ_UTXD0),
	};

	platform_device_register_resndata(NULL, "s3c2410-uart", port, res,
					  ARRAY_SIZE(res),
					  &s3c44b0x_uartcfg[port],
					  sizeof(s3c44b0x_uartcfg[port]));
}
