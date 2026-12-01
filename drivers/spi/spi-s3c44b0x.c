// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S3C44B0X SIO as an SPI controller: 8-bit words, MSB first, SPI
 * mode 3 only (SCK idles high, data goes out on the falling edge and is
 * sampled on the rising one), chip selects on GPIOs.
 *
 * One byte at a time, polled: the SIO has neither a FIFO nor a busy flag,
 * the end of a byte only sets its interrupt's pending bit. The interrupt
 * stays masked; its pending state is read and cleared by the irqchip's own
 * callbacks, called directly: through irq_get_irqchip_state() and
 * irq_set_irqchip_state(), which look up and lock the descriptor, a byte
 * took 13.5 us on the 60 MHz ARM7TDMI, directly 3.5 us. A byte takes
 * 16 (SBRDR + 1) MCLK on the wire.
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>

#define SIOCON		0x00
#define SIODAT		0x04
#define SBRDR		0x08
#define IVTCNT		0x0c

/* Internal clock, MSB first, transmit and receive, interrupt mode */
#define SIOCON_TXRX_INT	0x21
#define SIOCON_START	BIT(3)

#define SBRDR_MIN	1	/* MCLK / 4: 15 MHz at 60 MHz */
#define SBRDR_MAX	0xff
#define POLL_MAX	1000	/* reads of the pending state, a few bytes' time */

struct s3c44b0x_sio {
	void __iomem *regs;
	struct irq_data *irqd;		/* of the SIO interrupt, masked */
	unsigned long mclk;
};

static int s3c44b0x_sio_byte(struct s3c44b0x_sio *sio, u8 out, u8 *in)
{
	struct irq_chip *chip = sio->irqd->chip;
	bool done = false;
	int n;

	writel(out, sio->regs + SIODAT);
	writel(SIOCON_TXRX_INT | SIOCON_START, sio->regs + SIOCON);
	for (n = 0; !done && n < POLL_MAX; n++)
		chip->irq_get_irqchip_state(sio->irqd, IRQCHIP_STATE_PENDING,
					    &done);
	if (!done)
		return -ETIMEDOUT;
	chip->irq_set_irqchip_state(sio->irqd, IRQCHIP_STATE_PENDING, false);
	*in = readl(sio->regs + SIODAT);
	return 0;
}

static int s3c44b0x_sio_transfer_one(struct spi_controller *ctlr,
				     struct spi_device *spi,
				     struct spi_transfer *t)
{
	struct s3c44b0x_sio *sio = spi_controller_get_devdata(ctlr);
	const u8 *tx = t->tx_buf;
	u8 *rx = t->rx_buf;
	unsigned int i;
	u32 div;
	u8 in;
	int ret;

	/* Busy all along: let others run between the transfers */
	cond_resched();

	div = DIV_ROUND_UP(sio->mclk / 2, t->speed_hz) - 1;
	writel(clamp_t(u32, div, SBRDR_MIN, SBRDR_MAX), sio->regs + SBRDR);

	for (i = 0; i < t->len; i++) {
		ret = s3c44b0x_sio_byte(sio, tx ? tx[i] : 0, &in);
		if (ret) {
			dev_err(&ctlr->dev, "byte %u of %u timed out\n", i,
				t->len);
			return ret;
		}
		if (rx)
			rx[i] = in;
	}
	return 0;
}

static int s3c44b0x_sio_setup(struct spi_device *spi)
{
	if ((spi->mode & (SPI_CPOL | SPI_CPHA)) != SPI_MODE_3) {
		dev_err(&spi->dev, "SPI mode 3 only\n");
		return -EINVAL;
	}
	return 0;
}

static int s3c44b0x_sio_probe(struct platform_device *pdev)
{
	struct spi_controller *ctlr;
	struct s3c44b0x_sio *sio;
	struct clk *clk;
	int irq;

	ctlr = devm_spi_alloc_master(&pdev->dev, sizeof(*sio));
	if (!ctlr)
		return -ENOMEM;
	sio = spi_controller_get_devdata(ctlr);

	sio->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sio->regs))
		return PTR_ERR(sio->regs);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	sio->irqd = irq_get_irq_data(irq);
	if (!sio->irqd->chip->irq_get_irqchip_state ||
	    !sio->irqd->chip->irq_set_irqchip_state)
		return -ENODEV;
	clk = devm_clk_get_enabled(&pdev->dev, "mclk");
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	sio->mclk = clk_get_rate(clk);

	writel(SIOCON_TXRX_INT, sio->regs + SIOCON);
	writel(0, sio->regs + IVTCNT);
	irq_set_irqchip_state(irq, IRQCHIP_STATE_PENDING, false);

	ctlr->bus_num = pdev->id;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->min_speed_hz = DIV_ROUND_UP(sio->mclk / 2, SBRDR_MAX + 1);
	ctlr->max_speed_hz = sio->mclk / 2 / (SBRDR_MIN + 1);
	ctlr->use_gpio_descriptors = true;
	ctlr->setup = s3c44b0x_sio_setup;
	ctlr->transfer_one = s3c44b0x_sio_transfer_one;

	return devm_spi_register_controller(&pdev->dev, ctlr);
}

static struct platform_driver s3c44b0x_sio_driver = {
	.probe	= s3c44b0x_sio_probe,
	.driver	= {
		.name	= "s3c44b0x-sio",
	},
};
module_platform_driver(s3c44b0x_sio_driver);

MODULE_DESCRIPTION("Samsung S3C44B0X SIO as an SPI controller");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:s3c44b0x-sio");
