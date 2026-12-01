// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S3C44B0X SIO as an SPI controller: 8-bit words, MSB first, SPI
 * mode 3 only (SCK idles high, data goes out on the falling edge and is
 * sampled on the rising one), chip selects on GPIOs.
 *
 * Polled, one byte at a time: the SIO has neither a FIFO nor a busy flag,
 * the end of a byte only sets its interrupt's pending bit. The interrupt
 * stays masked; its pending state is read and cleared by the irqchip's own
 * callbacks, called directly: through irq_get_irqchip_state() and
 * irq_set_irqchip_state(), which look up and lock the descriptor, a byte
 * took 13.5 us on the 60 MHz ARM7TDMI, directly 3.5 us. A byte takes
 * 16 (SBRDR + 1) MCLK on the wire.
 *
 * With a BDMA channel (a second memory resource, its registers, and a
 * second interrupt, its own), a transfer of DMA_MIN bytes or more in one
 * direction runs on it while the caller sleeps: the SIO's DMA goes one way
 * only. Measured on the board, not in the datasheet:
 *  - BDCON resets to 0x0c, which disables the DMA requests
 *  - receiving, the SIO shifts in one more byte after the terminal count
 *    and keeps it in SIODAT, and MOSI holds the last bit sent: the first
 *    byte is polled, which sets MOSI (so all bytes sent must be 0x00, or
 *    all 0xff), the DMA takes the next len - 2, the last one is in SIODAT
 *  - there is no done flag in DMA mode: at the terminal count the last
 *    byte is still shifting, so the driver waits a byte time
 *  - receiving, the DMA misses the SIO's request when the bus is held for
 *    about a byte time (a line fill from 16-bit flash, a slow bank): the
 *    byte stays in SIODAT and both wait for ever. Re-enabling the request
 *    does not help, the start bit loses the byte. When the count has not
 *    moved for DMA_STALL_MS, the driver moves that byte by hand and starts
 *    the DMA again for the rest
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <linux/string.h>

#define SIOCON		0x00
#define SIODAT		0x04
#define SBRDR		0x08
#define IVTCNT		0x0c
#define DCNTZ		0x10

/* Internal clock, MSB first, transmit and receive or receive only */
#define SIOCON_TXRX	0x20
#define SIOCON_RX	0x00
#define SIOCON_INT	0x01		/* interrupt mode (masked) */
#define SIOCON_BDMA(ch)	(2 + (ch))	/* DMA mode, BDMA0 or 1 */
#define SIOCON_START	BIT(3)
#define DCNTZ_OFF(ch)	BIT(ch)		/* no DMA requests to BDMA0 or 1 */

#define SBRDR_MIN	1	/* MCLK / 4: 15 MHz at 60 MHz */
#define SBRDR_MAX	0xff
#define POLL_MAX	1000	/* reads of the pending state, a few bytes' time */

/* BDMA channel registers; BDMA0 and BDMA1 are 0x20 apart */
#define BDCON		0x00
#define BDISRC		0x04
#define BDIDES		0x08
#define BDICNT		0x0c
#define BDCDES		0x14
#define BDCCNT		0x18

#define BDCON_CANCEL	0x03
#define BD_ADDR		GENMASK(27, 0)
#define BD_INC		(1 << 28)	/* BDISRC: bytes, increment */
#define BD_FIXED	(3 << 28)	/* BDISRC: bytes, fixed */
#define BD_M2IO		(1 << 30)	/* BDIDES: direction */
#define BD_IO2M		(2 << 30)
#define BD_SIO		(3 << 30)	/* BDICNT: requests from the SIO */
#define BD_UNIT		(1 << 26)	/* a byte a request */
#define BD_INT_TC	(3 << 22)	/* interrupt at the terminal count */
#define BD_EN		BIT(20)
#define BD_COUNT	GENMASK(19, 0)

#define DMA_MIN		64
#define DMA_STALL_MS	20	/* the count not moving: a missed request */

struct s3c44b0x_sio {
	struct device *dev;
	void __iomem *regs;
	u32 siodat;			/* bus address of SIODAT */
	struct irq_data *irqd;		/* of the SIO interrupt, masked */
	unsigned long mclk;
	unsigned int byte_us;		/* a byte at the current speed */
	void __iomem *bdma;		/* NULL: no DMA */
	unsigned int ch;		/* BDMA0 or 1 */
	struct completion dma_done;
	unsigned int dma_resumes;	/* missed requests so far */
};

/* The end of a byte: the SIO interrupt's pending bit */
static int s3c44b0x_sio_wait(struct s3c44b0x_sio *sio)
{
	struct irq_chip *chip = sio->irqd->chip;
	bool done = false;
	int n;

	for (n = 0; !done && n < POLL_MAX; n++)
		chip->irq_get_irqchip_state(sio->irqd, IRQCHIP_STATE_PENDING,
					    &done);
	if (!done)
		return -ETIMEDOUT;
	chip->irq_set_irqchip_state(sio->irqd, IRQCHIP_STATE_PENDING, false);
	return 0;
}

static int s3c44b0x_sio_byte(struct s3c44b0x_sio *sio, u8 out, u8 *in)
{
	int ret;

	writel(out, sio->regs + SIODAT);
	writel(SIOCON_TXRX | SIOCON_INT | SIOCON_START, sio->regs + SIOCON);
	ret = s3c44b0x_sio_wait(sio);
	if (!ret)
		*in = readl(sio->regs + SIODAT);
	return ret;
}

static int s3c44b0x_sio_poll(struct s3c44b0x_sio *sio, struct spi_transfer *t)
{
	const u8 *tx = t->tx_buf;
	u8 *rx = t->rx_buf;
	unsigned int i;
	u8 in;
	int ret;

	for (i = 0; i < t->len; i++) {
		ret = s3c44b0x_sio_byte(sio, tx ? tx[i] : 0, &in);
		if (ret) {
			dev_err(sio->dev, "byte %u of %u timed out\n", i,
				t->len);
			return ret;
		}
		if (rx)
			rx[i] = in;
	}
	return 0;
}

static irqreturn_t s3c44b0x_sio_dma_irq(int irq, void *data)
{
	struct s3c44b0x_sio *sio = data;

	complete(&sio->dma_done);
	return IRQ_HANDLED;
}

/* One way: len bytes into or from buf (a bus address) */
static void s3c44b0x_sio_dma_start(struct s3c44b0x_sio *sio, u32 buf,
				   u32 len, bool rx)
{
	u32 cnt = BD_SIO | BD_UNIT | BD_INT_TC | len;

	reinit_completion(&sio->dma_done);
	writel(readl(sio->regs + DCNTZ) & ~DCNTZ_OFF(sio->ch),
	       sio->regs + DCNTZ);
	if (rx) {
		writel(SIOCON_RX, sio->regs + SIOCON);
		writel(BD_FIXED | sio->siodat, sio->bdma + BDISRC);
		writel(BD_IO2M | BD_INC | buf, sio->bdma + BDIDES);
	} else {
		writel(SIOCON_TXRX, sio->regs + SIOCON);
		writel(BD_INC | buf, sio->bdma + BDISRC);
		writel(BD_M2IO | BD_FIXED | sio->siodat, sio->bdma + BDIDES);
	}
	/* Enabled after the other bits */
	writel(cnt, sio->bdma + BDICNT);
	writel(cnt | BD_EN, sio->bdma + BDICNT);
	/* Receiving starts on the start bit, transmitting by itself */
	writel(rx ? SIOCON_RX | SIOCON_BDMA(sio->ch) | SIOCON_START :
		    SIOCON_TXRX | SIOCON_BDMA(sio->ch), sio->regs + SIOCON);
}

/* The SIO stops asking, the channel drops what is left */
static void s3c44b0x_sio_dma_cancel(struct s3c44b0x_sio *sio)
{
	writel(readl(sio->regs + DCNTZ) | DCNTZ_OFF(sio->ch),
	       sio->regs + DCNTZ);
	writel(BDCON_CANCEL, sio->bdma + BDCON);
}

/* After the terminal count, the last byte still shifting: back to polling */
static void s3c44b0x_sio_dma_stop(struct s3c44b0x_sio *sio)
{
	udelay(sio->byte_us);
	writel(readl(sio->regs + DCNTZ) | DCNTZ_OFF(sio->ch),
	       sio->regs + DCNTZ);
	writel(SIOCON_TXRX | SIOCON_INT, sio->regs + SIOCON);
	sio->irqd->chip->irq_set_irqchip_state(sio->irqd,
					       IRQCHIP_STATE_PENDING, false);
}

/*
 * The receive DMA into rx (at bus address buf) missed the request for the
 * byte in SIODAT: store it where the DMA would have and start the DMA
 * again for the rest. 1 if it was the last one: the byte after it, which
 * the SIO shifts in after the terminal count, is then shifted in by hand
 */
static int s3c44b0x_sio_dma_resume(struct s3c44b0x_sio *sio, u8 *rx, u32 buf)
{
	u32 dst = readl(sio->bdma + BDCDES) & BD_ADDR;
	u32 left = readl(sio->bdma + BDCCNT) & BD_COUNT;
	int ret;

	s3c44b0x_sio_dma_cancel(sio);
	rx[dst - buf] = readl(sio->regs + SIODAT);
	dev_warn_ratelimited(sio->dev, "receive DMA missed a request (%u)\n",
			     ++sio->dma_resumes);
	if (left > 1) {
		s3c44b0x_sio_dma_start(sio, dst + 1, left - 1, true);
		return 0;
	}
	writel(SIOCON_RX | SIOCON_INT | SIOCON_START, sio->regs + SIOCON);
	ret = s3c44b0x_sio_wait(sio);
	return ret ? ret : 1;
}

/* Until the terminal count of len bytes; rx and buf when receiving */
static int s3c44b0x_sio_dma_wait(struct s3c44b0x_sio *sio, u8 *rx, u32 buf,
				 u32 len)
{
	unsigned long stall = msecs_to_jiffies(DMA_STALL_MS);
	u32 left = len, now;
	int ret;

	while (!wait_for_completion_timeout(&sio->dma_done, stall)) {
		now = readl(sio->bdma + BDCCNT) & BD_COUNT;
		if (now == left) {
			if (!rx) {
				s3c44b0x_sio_dma_cancel(sio);
				return -ETIMEDOUT;
			}
			ret = s3c44b0x_sio_dma_resume(sio, rx, buf);
			if (ret)
				return min(ret, 0);
			now = readl(sio->bdma + BDCCNT) & BD_COUNT;
		}
		left = now;
	}
	return 0;
}

static int s3c44b0x_sio_dma_tx(struct s3c44b0x_sio *sio, struct spi_transfer *t)
{
	dma_addr_t buf;
	int ret;

	buf = dma_map_single(sio->dev, (void *)t->tx_buf, t->len,
			     DMA_TO_DEVICE);
	if (dma_mapping_error(sio->dev, buf))
		return -ENOMEM;
	s3c44b0x_sio_dma_start(sio, buf, t->len, false);
	ret = s3c44b0x_sio_dma_wait(sio, NULL, buf, t->len);
	s3c44b0x_sio_dma_stop(sio);
	dma_unmap_single(sio->dev, buf, t->len, DMA_TO_DEVICE);
	return ret;
}

/* The first byte polled, the DMA's in between, the last from SIODAT */
static int s3c44b0x_sio_dma_rx(struct s3c44b0x_sio *sio, struct spi_transfer *t)
{
	const u8 *tx = t->tx_buf;
	u8 *rx = t->rx_buf;
	u32 len = t->len - 2;
	dma_addr_t buf;
	int ret;

	ret = s3c44b0x_sio_byte(sio, tx ? tx[0] : 0, rx);
	if (ret)
		return ret;
	buf = dma_map_single(sio->dev, rx + 1, len, DMA_FROM_DEVICE);
	if (dma_mapping_error(sio->dev, buf))
		return -ENOMEM;
	s3c44b0x_sio_dma_start(sio, buf, len, true);
	ret = s3c44b0x_sio_dma_wait(sio, rx + 1, buf, len);
	s3c44b0x_sio_dma_stop(sio);
	dma_unmap_single(sio->dev, buf, len, DMA_FROM_DEVICE);
	rx[t->len - 1] = readl(sio->regs + SIODAT);
	return ret;
}

/*
 * One way and long enough; receiving, the bytes sent all 0x00 or all 0xff,
 * what MOSI holds after the first
 */
static bool s3c44b0x_sio_can_dma(struct s3c44b0x_sio *sio,
				 struct spi_transfer *t)
{
	const u8 *tx = t->tx_buf;

	if (!sio->bdma || t->len < DMA_MIN || t->len > BD_COUNT)
		return false;
	if (!t->rx_buf)
		return tx != NULL;
	return !tx || ((tx[0] == 0x00 || tx[0] == 0xff) &&
		       !memchr_inv(tx, tx[0], t->len));
}

static int s3c44b0x_sio_transfer_one(struct spi_controller *ctlr,
				     struct spi_device *spi,
				     struct spi_transfer *t)
{
	struct s3c44b0x_sio *sio = spi_controller_get_devdata(ctlr);
	u32 div;

	/* Busy all along when polling: let others run between the transfers */
	cond_resched();

	div = DIV_ROUND_UP(sio->mclk / 2, t->speed_hz) - 1;
	div = clamp_t(u32, div, SBRDR_MIN, SBRDR_MAX);
	writel(div, sio->regs + SBRDR);
	sio->byte_us = DIV_ROUND_UP(16 * (div + 1) * 1000, sio->mclk / 1000);

	if (!s3c44b0x_sio_can_dma(sio, t))
		return s3c44b0x_sio_poll(sio, t);
	return t->rx_buf ? s3c44b0x_sio_dma_rx(sio, t) :
			   s3c44b0x_sio_dma_tx(sio, t);
}

static int s3c44b0x_sio_setup(struct spi_device *spi)
{
	if ((spi->mode & (SPI_CPOL | SPI_CPHA)) != SPI_MODE_3) {
		dev_err(&spi->dev, "SPI mode 3 only\n");
		return -EINVAL;
	}
	return 0;
}

/* The BDMA channel, if the device has one: no requests yet, its interrupt */
static int s3c44b0x_sio_dma_probe(struct platform_device *pdev,
				  struct s3c44b0x_sio *sio)
{
	struct resource *res;
	int irq;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res)
		return 0;
	sio->bdma = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(sio->bdma))
		return PTR_ERR(sio->bdma);
	sio->ch = (res->start >> 5) & 1;
	irq = platform_get_irq(pdev, 1);
	if (irq < 0)
		return irq;

	init_completion(&sio->dma_done);
	writel(readl(sio->regs + DCNTZ) | DCNTZ_OFF(sio->ch),
	       sio->regs + DCNTZ);
	writel(0, sio->bdma + BDCON);
	return devm_request_irq(&pdev->dev, irq, s3c44b0x_sio_dma_irq, 0,
				dev_name(&pdev->dev), sio);
}

static int s3c44b0x_sio_probe(struct platform_device *pdev)
{
	struct spi_controller *ctlr;
	struct s3c44b0x_sio *sio;
	struct resource *res;
	struct clk *clk;
	int irq, ret;

	ctlr = devm_spi_alloc_master(&pdev->dev, sizeof(*sio));
	if (!ctlr)
		return -ENOMEM;
	sio = spi_controller_get_devdata(ctlr);
	sio->dev = &pdev->dev;

	sio->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sio->regs))
		return PTR_ERR(sio->regs);
	sio->siodat = res->start + SIODAT;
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

	writel(SIOCON_TXRX | SIOCON_INT, sio->regs + SIOCON);
	writel(0, sio->regs + IVTCNT);
	irq_set_irqchip_state(irq, IRQCHIP_STATE_PENDING, false);
	ret = s3c44b0x_sio_dma_probe(pdev, sio);
	if (ret)
		return ret;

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
