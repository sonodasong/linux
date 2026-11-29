// SPDX-License-Identifier: GPL-2.0
//
// 100ask JZ2440: S3C2440A, 12 MHz crystal, 64 MB SDRAM, 2 MB NOR,
// 256 MB NAND (K9F2G08U0C), DM9000C, 4.3" 480x272 LCD (AT043TN24), microSD
//
// Based on mach-mini2440.c

#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/init.h>
#include <linux/gpio.h>
#include <linux/gpio/machine.h>
#include <linux/gpio_keys.h>
#include <linux/input.h>
#include <linux/io.h>
#include <linux/serial_core.h>
#include <linux/serial_s3c.h>
#include <linux/dm9000.h>
#include <linux/platform_device.h>
#include <linux/mmc/host.h>

#include <asm/mach/arch.h>
#include <asm/mach/map.h>
#include <asm/mach-types.h>

#include <linux/platform_data/fb-s3c2410.h>
#include <linux/platform_data/leds-s3c24xx.h>
#include <linux/platform_data/mtd-nand-s3c2410.h>
#include <linux/platform_data/mmc-s3cmci.h>

#include <linux/mtd/mtd.h>
#include <linux/mtd/rawnand.h>
#include <linux/mtd/partitions.h>

#include "regs-gpio.h"
#include "irqs.h"
#include "gpio-samsung.h"
#include "gpio-cfg.h"
#include "devs.h"
#include "cpu.h"
#include "s3c24xx.h"

static struct map_desc jz2440_iodesc[] __initdata = {
};

#define UCON	S3C2410_UCON_DEFAULT
#define ULCON	(S3C2410_LCON_CS8 | S3C2410_LCON_PNONE | S3C2410_LCON_STOPB)
#define UFCON	(S3C2410_UFCON_RXTRIG8 | S3C2410_UFCON_FIFOMODE)

static struct s3c2410_uartcfg jz2440_uartcfgs[] __initdata = {
	[0] = { .hwport = 0, .ucon = UCON, .ulcon = ULCON, .ufcon = UFCON },
	[1] = { .hwport = 1, .ucon = UCON, .ulcon = ULCON, .ufcon = UFCON },
	[2] = { .hwport = 2, .ucon = UCON, .ulcon = ULCON, .ufcon = UFCON },
};

/* LCD: InnoLux AT043TN24, 480x272 RGB565 (VD3-7, VD10-15, VD19-23) */

static struct s3c2410fb_display jz2440_lcd_cfg __initdata = {
	.type		= S3C2410_LCDCON1_TFT,
	.width		= 480,
	.height		= 272,
	.xres		= 480,
	.yres		= 272,
	.bpp		= 16,
	.pixclock	= 100000,	/* VCLK 10 MHz (CLKVAL 4 at HCLK 100 MHz) */
	.left_margin	= 2,
	.right_margin	= 2,
	.hsync_len	= 41,
	.upper_margin	= 2,
	.lower_margin	= 2,
	.vsync_len	= 10,
	.lcdcon5	= S3C2410_LCDCON5_FRM565 | S3C2410_LCDCON5_INVVLINE |
			  S3C2410_LCDCON5_INVVFRAME | S3C2410_LCDCON5_HWSWP,
};

#define GPCCON_MASK(x)	(3 << ((x) * 2))
#define GPDCON_MASK(x)	(3 << ((x) * 2))

static struct s3c2410fb_mach_info jz2440_fb_info __initdata = {
	.displays	 = &jz2440_lcd_cfg,
	.num_displays	 = 1,
	.default_display = 0,

	/* VCLK, VLINE, VFRAME, VM and the data lines, no pull-ups */
	.gpcup		= (0xf << 1) | (0x3f << 10),
	.gpccon		= S3C2410_GPC1_VCLK | S3C2410_GPC2_VLINE |
			  S3C2410_GPC3_VFRAME | S3C2410_GPC4_VM |
			  S3C2410_GPC10_VD2 | S3C2410_GPC11_VD3 |
			  S3C2410_GPC12_VD4 | S3C2410_GPC13_VD5 |
			  S3C2410_GPC14_VD6 | S3C2410_GPC15_VD7,
	.gpccon_mask	= GPCCON_MASK(1) | GPCCON_MASK(2) | GPCCON_MASK(3) |
			  GPCCON_MASK(4) | GPCCON_MASK(10) | GPCCON_MASK(11) |
			  GPCCON_MASK(12) | GPCCON_MASK(13) | GPCCON_MASK(14) |
			  GPCCON_MASK(15),
	.gpccon_reg	= S3C2410_GPCCON,
	.gpcup_reg	= S3C2410_GPCUP,

	.gpdup		= (0x3f << 2) | (0x3f << 10),
	.gpdcon		= S3C2410_GPD2_VD10 | S3C2410_GPD3_VD11 |
			  S3C2410_GPD4_VD12 | S3C2410_GPD5_VD13 |
			  S3C2410_GPD6_VD14 | S3C2410_GPD7_VD15 |
			  S3C2410_GPD10_VD18 | S3C2410_GPD11_VD19 |
			  S3C2410_GPD12_VD20 | S3C2410_GPD13_VD21 |
			  S3C2410_GPD14_VD22 | S3C2410_GPD15_VD23,
	.gpdcon_mask	= GPDCON_MASK(2) | GPDCON_MASK(3) | GPDCON_MASK(4) |
			  GPDCON_MASK(5) | GPDCON_MASK(6) | GPDCON_MASK(7) |
			  GPDCON_MASK(10) | GPDCON_MASK(11) | GPDCON_MASK(12) |
			  GPDCON_MASK(13) | GPDCON_MASK(14) | GPDCON_MASK(15),
	.gpdcon_reg	= S3C2410_GPDCON,
	.gpdup_reg	= S3C2410_GPDUP,
};

/* microSD on the SDI: card detect on GPG8 (EINT16), no write protect */

static struct s3c24xx_mci_pdata jz2440_mmc_cfg __initdata = {
	.no_wprotect	= 1,
	.set_power	= s3c24xx_mci_def_set_power,
	.ocr_avail	= MMC_VDD_32_33 | MMC_VDD_33_34,
};

static struct gpiod_lookup_table jz2440_mmc_gpio_table = {
	.dev_id = "s3c2440-sdi",
	.table = {
		GPIO_LOOKUP("GPIOG", 8, "cd", GPIO_ACTIVE_LOW),
		GPIO_LOOKUP_IDX("GPIOE",  5, "bus", 0, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPIOE",  6, "bus", 1, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPIOE",  7, "bus", 2, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPIOE",  8, "bus", 3, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPIOE",  9, "bus", 4, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPIOE", 10, "bus", 5, GPIO_ACTIVE_HIGH),
		{ },
	},
};

/*
 * NAND: U-Boot and its environment where the vendor layout has them, an 8 MB
 * kernel (a uImage, which U-Boot loads) and UBI on the rest. Software Hamming
 * ECC with the default large page layout, as U-Boot and the vendor software;
 * no BBT in flash (it would be written to the last blocks).
 */

static struct mtd_partition jz2440_nand_part[] __initdata = {
	{
		.name	= "u-boot",
		.offset	= 0,
		.size	= SZ_256K,
	}, {
		.name	= "u-boot-env",
		.offset	= MTDPART_OFS_APPEND,
		.size	= SZ_128K,
	}, {
		.name	= "kernel",
		.offset	= MTDPART_OFS_APPEND,
		.size	= SZ_8M,
	}, {
		.name	= "ubi",
		.offset	= MTDPART_OFS_APPEND,
		.size	= MTDPART_SIZ_FULL,
	},
};

static struct s3c2410_nand_set jz2440_nand_sets[] __initdata = {
	{
		.name		= "nand",
		.nr_chips	= 1,
		.nr_partitions	= ARRAY_SIZE(jz2440_nand_part),
		.partitions	= jz2440_nand_part,
	},
};

/* ns; at HCLK 100 MHz the same register values as U-Boot: 1, 3, 1 */
static struct s3c2410_platform_nand jz2440_nand_info __initdata = {
	.tacls		= 20,
	.twrph0		= 40,
	.twrph1		= 20,
	.nr_sets	= ARRAY_SIZE(jz2440_nand_sets),
	.sets		= jz2440_nand_sets,
	.engine_type	= NAND_ECC_ENGINE_TYPE_SOFT,
};

/*
 * DM9000C on nGCS4, 16 bit, CMD on ADDR2: index port, data port; INT on
 * EINT7. No EEPROM: the locally administered address U-Boot uses too.
 */

static struct resource jz2440_dm9k_resource[] = {
	[0] = DEFINE_RES_MEM(S3C2410_CS4, 4),
	[1] = DEFINE_RES_MEM(S3C2410_CS4 + 4, 4),
	[2] = DEFINE_RES_NAMED(IRQ_EINT7, 1, NULL, IORESOURCE_IRQ |
			       IORESOURCE_IRQ_HIGHEDGE),
};

static struct dm9000_plat_data jz2440_dm9k_pdata = {
	.flags		= DM9000_PLATF_16BITONLY | DM9000_PLATF_NO_EEPROM,
	.dev_addr	= { 0x02, 0x00, 0x00, 0x24, 0x40, 0x01 },
};

static struct platform_device jz2440_device_eth = {
	.name		= "dm9000",
	.id		= -1,
	.num_resources	= ARRAY_SIZE(jz2440_dm9k_resource),
	.resource	= jz2440_dm9k_resource,
	.dev		= {
		.platform_data	= &jz2440_dm9k_pdata,
	},
};

/* Keys S2, S3, S4: GPF0 (EINT0), GPF2 (EINT2), GPG3 (EINT11), low when pressed */

static struct gpio_keys_button jz2440_buttons[] = {
	{ .gpio = S3C2410_GPF(0), .code = KEY_F1, .desc = "S2", .active_low = 1 },
	{ .gpio = S3C2410_GPF(2), .code = KEY_F2, .desc = "S3", .active_low = 1 },
	{ .gpio = S3C2410_GPG(3), .code = KEY_F3, .desc = "S4", .active_low = 1 },
};

static struct gpio_keys_platform_data jz2440_button_data = {
	.buttons	= jz2440_buttons,
	.nbuttons	= ARRAY_SIZE(jz2440_buttons),
};

static struct platform_device jz2440_button_device = {
	.name		= "gpio-keys",
	.id		= -1,
	.dev		= {
		.platform_data	= &jz2440_button_data,
	},
};

/* LEDs on GPF4, GPF5, GPF6, lit when low */

#define JZ2440_LED(_n, _pin, _trigger)					\
static struct gpiod_lookup_table jz2440_led##_n##_gpio_table = {	\
	.dev_id = "s3c24xx_led." #_n,					\
	.table = {							\
		GPIO_LOOKUP("GPIOF", _pin, NULL, GPIO_ACTIVE_LOW),	\
		{ },							\
	},								\
};									\
static struct s3c24xx_led_platdata jz2440_led##_n##_pdata = {		\
	.name		= "led" #_n,					\
	.def_trigger	= _trigger,					\
};									\
static struct platform_device jz2440_led##_n = {			\
	.name		= "s3c24xx_led",				\
	.id		= _n,						\
	.dev		= {						\
		.platform_data	= &jz2440_led##_n##_pdata,		\
	},								\
}

JZ2440_LED(1, 4, "heartbeat");
JZ2440_LED(2, 5, "nand-disk");
JZ2440_LED(4, 6, NULL);

static struct platform_device *jz2440_devices[] __initdata = {
	&s3c_device_ohci,
	&s3c_device_wdt,
	&s3c_device_rtc,
	&s3c_device_lcd,
	&s3c_device_nand,
	&s3c_device_sdi,
	&s3c2440_device_dma,
	&jz2440_device_eth,
	&jz2440_button_device,
	&jz2440_led1,
	&jz2440_led2,
	&jz2440_led4,
};

static void __init jz2440_map_io(void)
{
	s3c24xx_init_io(jz2440_iodesc, ARRAY_SIZE(jz2440_iodesc));
	s3c24xx_init_uarts(jz2440_uartcfgs, ARRAY_SIZE(jz2440_uartcfgs));
	s3c24xx_set_timer_source(S3C24XX_PWM3, S3C24XX_PWM4);
}

static void __init jz2440_init_time(void)
{
	s3c2440_init_clocks(12000000);
	s3c24xx_timer_init();
}

static void __init jz2440_init(void)
{
	/* Backlight (MP3202 EN) on GPB0: on */
	WARN_ON(gpio_request_one(S3C2410_GPB(0), GPIOF_OUT_INIT_HIGH, NULL));
	gpio_free(S3C2410_GPB(0));

	s3c24xx_fb_set_platdata(&jz2440_fb_info);
	gpiod_add_lookup_table(&jz2440_mmc_gpio_table);
	s3c24xx_mci_set_platdata(&jz2440_mmc_cfg);
	s3c_nand_set_platdata(&jz2440_nand_info);

	gpiod_add_lookup_table(&jz2440_led1_gpio_table);
	gpiod_add_lookup_table(&jz2440_led2_gpio_table);
	gpiod_add_lookup_table(&jz2440_led4_gpio_table);

	platform_add_devices(jz2440_devices, ARRAY_SIZE(jz2440_devices));
}

MACHINE_START(JZ2440, "JZ2440")
	.atag_offset	= 0x100,
	.nr_irqs	= NR_IRQS_S3C2440,
	.map_io		= jz2440_map_io,
	.init_machine	= jz2440_init,
	.init_irq	= s3c2440_init_irq,
	.init_time	= jz2440_init_time,
MACHINE_END
