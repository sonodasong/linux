// SPDX-License-Identifier: GPL-2.0
/*
 * TXMCU TX-3C: S3C44B0X (ARM7TDMI, no MMU) at 60 MHz from a 10 MHz crystal,
 * 8 MB SDRAM, 2 MB NOR (SST39VF1601), 16 MB NAND (K9F2808U0C), RTL8019AS.
 * U-Boot sets up clock and memory and boots this with ATAGs; the exception
 * vectors at 0 (NOR) forward to the start of SDRAM.
 */

#include <linux/gpio/consumer.h>
#include <linux/gpio/machine.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/mmc/host.h>
#include <linux/mtd/partitions.h>
#include <linux/mtd/physmap.h>
#include <linux/mtd/platnand.h>
#include <linux/platform_data/rtl8019.h>
#include <linux/platform_device.h>
#include <linux/spi/mmc_spi.h>
#include <linux/spi/spi.h>
#include <asm/mach/arch.h>
#include <asm/mach-types.h>

#include "common.h"
#include "s3c44b0x.h"

#define TX3C_XTAL	10000000

#define BANKCON3	S3C44B0X_REG(0x01c80010)

/*
 * NOR flash: SST39VF1601 on bank 0, 16 bit, no usable CFI query. Without
 * MMU, ioremap() of 0 gives NULL: use the copy at 2 MB (bank 0 is 32 MB,
 * the chip repeats every 2 MB). Read only, as a ROM: the exception vectors
 * are fetched from this chip, so an interrupt while a command has it out of
 * read mode (the ID query of a probe, a write) crashes. U-Boot writes it
 */
static struct mtd_partition tx3c_nor_parts[] = {
	{
		.name		= "u-boot",
		.offset		= 0,
		.size		= 0x80000,
		.mask_flags	= MTD_WRITEABLE,
	}, {
		.name		= "u-boot-env",
		.offset		= 0x80000,
		.size		= 0x10000,
	}, {
		.name		= "nor",
		.offset		= 0x90000,
		.size		= MTDPART_SIZ_FULL,
	},
};

static struct physmap_flash_data tx3c_nor_data = {
	.width		= 2,
	.probe_type	= "map_rom",
	.parts		= tx3c_nor_parts,
	.nr_parts	= ARRAY_SIZE(tx3c_nor_parts),
};

static struct resource tx3c_nor_res[] = {
	DEFINE_RES_MEM(0x00200000, 0x00200000),
};

/*
 * NAND flash: K9F2808U0C (16 MB, 512-byte pages) on bank 4, 8 bit. No NAND
 * controller: data at +0, CLE on A1 (+2), ALE on A2 (+4); CE on GPC9
 * (active low), R/B on GPC8, both shared with the LCD data lines. CE goes
 * through gpiolib, which locks the read-modify-write of PDATC: other pins
 * of port C serve other drivers (the LEDs)
 */
static struct gpiod_lookup_table tx3c_nand_gpio_table = {
	.dev_id = "gen_nand",
	.table = {
		GPIO_LOOKUP("GPC", 9, "ce", GPIO_ACTIVE_LOW),
		GPIO_LOOKUP("GPC", 8, "rb", GPIO_ACTIVE_HIGH),
		{ }
	},
};

static struct gpio_desc *tx3c_nand_ce, *tx3c_nand_rb;

static struct mtd_partition tx3c_nand_parts[] = {
	{
		.name	= "kernel",
		.offset	= 0,
		.size	= 0x600000,
	}, {
		.name	= "ubi",
		.offset	= 0x600000,
		.size	= MTDPART_SIZ_FULL,
	},
};

static void tx3c_nand_cmd_ctrl(struct nand_chip *chip, int cmd,
			       unsigned int ctrl)
{
	void __iomem *base = chip->legacy.IO_ADDR_W;

	if (ctrl & NAND_CTRL_CHANGE)
		gpiod_set_value(tx3c_nand_ce, !!(ctrl & NAND_NCE));

	if (cmd == NAND_CMD_NONE)
		return;
	if (ctrl & NAND_CLE)
		writeb(cmd, base + 2);
	else if (ctrl & NAND_ALE)
		writeb(cmd, base + 4);
}

static int tx3c_nand_dev_ready(struct nand_chip *chip)
{
	return gpiod_get_value(tx3c_nand_rb);
}

/* CE deselected, R/B an input */
static int tx3c_nand_probe(struct platform_device *pdev)
{
	tx3c_nand_ce = devm_gpiod_get(&pdev->dev, "ce", GPIOD_OUT_LOW);
	if (IS_ERR(tx3c_nand_ce))
		return PTR_ERR(tx3c_nand_ce);
	tx3c_nand_rb = devm_gpiod_get(&pdev->dev, "rb", GPIOD_IN);
	return PTR_ERR_OR_ZERO(tx3c_nand_rb);
}

static struct platform_nand_data tx3c_nand_data = {
	.chip = {
		.nr_chips	= 1,
		.chip_delay	= 20,
		.partitions	= tx3c_nand_parts,
		.nr_partitions	= ARRAY_SIZE(tx3c_nand_parts),
	},
	.ctrl = {
		.probe		= tx3c_nand_probe,
		.cmd_ctrl	= tx3c_nand_cmd_ctrl,
		.dev_ready	= tx3c_nand_dev_ready,
	},
};

static struct resource tx3c_nand_res[] = {
	DEFINE_RES_MEM(0x08000000, 0x8),
};

/* LEDs D703-D705 (LED1-3) on GPC1-3 through inverters: lit when high */
static struct gpiod_lookup_table tx3c_leds_gpio_table = {
	.dev_id = "leds-gpio",
	.table = {
		GPIO_LOOKUP_IDX("GPC", 1, NULL, 0, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPC", 2, NULL, 1, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("GPC", 3, NULL, 2, GPIO_ACTIVE_HIGH),
		{ }
	},
};

static struct gpio_led tx3c_leds[] = {
	{ .name = "led1", .default_trigger = "heartbeat" },
	{ .name = "led2" },
	{ .name = "led3" },
};

static struct gpio_led_platform_data tx3c_leds_data = {
	.leds		= tx3c_leds,
	.num_leds	= ARRAY_SIZE(tx3c_leds),
};

/*
 * SD card on the SIO (spi-s3c44b0x, mmc_spi): MOSI PF5, MISO PF7, SCK PF8
 * (function 3, pull-ups on), CS GPE5.
 * The SIO runs at most at MCLK / 4, 15 MHz; data blocks go on BDMA1
 */
#define PCONF_SIO_MASK		((7 << 10) | (7 << 16) | (7 << 19))
#define PCONF_SIO		((3 << 10) | (3 << 16) | (3 << 19))
#define PUPF_SIO		(BIT(5) | BIT(7) | BIT(8))

static struct resource tx3c_sio_res[] = {
	DEFINE_RES_MEM(S3C44B0X_SIO, 0x14),
	DEFINE_RES_IRQ(IRQ_SIO),
	DEFINE_RES_MEM(S3C44B0X_BDMA1, 0x1c),
	DEFINE_RES_IRQ(IRQ_BDMA1),
};

static struct gpiod_lookup_table tx3c_sio_gpio_table = {
	.dev_id = "spi0",
	.table = {
		GPIO_LOOKUP_IDX("GPE", 5, "cs", 0, GPIO_ACTIVE_LOW),
		{ }
	},
};

/*
 * 3.3 V; no card detect, so the MMC core checks for the card every second.
 * 16 segments of a page make the largest request (64 KB) and keep the
 * scatterlists of the 64 queued requests at 16 KB instead of 128
 */
static struct mmc_spi_platform_data tx3c_sd_data = {
	.caps		= MMC_CAP_NEEDS_POLL,
	.max_segs	= 16,
	.ocr_mask	= MMC_VDD_32_33 | MMC_VDD_33_34,
};

static struct spi_board_info tx3c_spi_devices[] = {
	{
		.modalias	= "mmc-spi-slot",
		.platform_data	= &tx3c_sd_data,
		.max_speed_hz	= 15000000,
		.bus_num	= 0,
		.chip_select	= 0,
		.mode		= SPI_MODE_3,
	},
};

/*
 * RTL8019AS on bank 3: SA0-4 on A1-5 (registers 2 bytes apart), 16-bit data
 * port, INT on EINT1 (GPG1, active high). IOCHRDY is not connected, so the
 * bank's access time alone covers the chip: measured, Tacc 3 clocks fails,
 * 4 and up work; this is Tacs, Tcos, Toch, Tcah 2 and Tacc 8 clocks
 */
#define BANKCON3_RTL8019	0x55ac
#define PCONG_EINT1		(3 << 2)

static struct rtl8019_platform_data tx3c_eth_data = {
	.reg_shift	= 1,
	.mac_addr	= { 0x02, 0x00, 0x00, 0x44, 0xb0, 0x01 },
};

static struct resource tx3c_eth_res[] = {
	DEFINE_RES_MEM(0x06000000, 0x40),
	DEFINE_RES_IRQ_NAMED(IRQ_EINT1, "eint1"),
};

static void __init tx3c_init_time(void)
{
	s3c44b0x_init_time(TX3C_XTAL);
}

static void __init tx3c_init(void)
{
	s3c44b0x_init_gpio();
	s3c44b0x_add_uart(0);

	platform_device_register_resndata(NULL, "physmap-flash", 0,
					  tx3c_nor_res, ARRAY_SIZE(tx3c_nor_res),
					  &tx3c_nor_data, sizeof(tx3c_nor_data));

	gpiod_add_lookup_table(&tx3c_nand_gpio_table);
	platform_device_register_resndata(NULL, "gen_nand", -1,
					  tx3c_nand_res, ARRAY_SIZE(tx3c_nand_res),
					  &tx3c_nand_data, sizeof(tx3c_nand_data));

	gpiod_add_lookup_table(&tx3c_leds_gpio_table);
	platform_device_register_data(NULL, "leds-gpio", -1,
				      &tx3c_leds_data, sizeof(tx3c_leds_data));

	writel((readl(S3C44B0X_PCONF) & ~PCONF_SIO_MASK) | PCONF_SIO,
	       S3C44B0X_PCONF);
	writel(readl(S3C44B0X_PUPF) & ~PUPF_SIO, S3C44B0X_PUPF);
	gpiod_add_lookup_table(&tx3c_sio_gpio_table);
	platform_device_register_simple("s3c44b0x-sio", 0, tx3c_sio_res,
					ARRAY_SIZE(tx3c_sio_res));
	spi_register_board_info(tx3c_spi_devices, ARRAY_SIZE(tx3c_spi_devices));

	writel(BANKCON3_RTL8019, BANKCON3);
	writel(readl(S3C44B0X_PCONG) | PCONG_EINT1, S3C44B0X_PCONG);
	tx3c_eth_res[1].flags |= IORESOURCE_IRQ_HIGHLEVEL;
	platform_device_register_resndata(NULL, "rtl8019", -1,
					  tx3c_eth_res, ARRAY_SIZE(tx3c_eth_res),
					  &tx3c_eth_data, sizeof(tx3c_eth_data));
}

MACHINE_START(TX3C, "TXMCU TX-3C")
	.atag_offset	= 0x100,
	.init_early	= s3c44b0x_cache_init,
	.init_irq	= s3c44b0x_init_irq,
	.init_time	= tx3c_init_time,
	.init_machine	= tx3c_init,
	.restart	= s3c44b0x_restart,
MACHINE_END
