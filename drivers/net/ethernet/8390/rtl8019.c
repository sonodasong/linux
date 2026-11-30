// SPDX-License-Identifier: GPL-2.0
/*
 * Realtek RTL8019AS (NE2000 compatible) on a CPU bus: registers reg_shift
 * apart, a 16-bit data port, the 16 KB buffer at pages 0x40-0x7f. The 8390
 * core (lib8390) does the rest, with its page lock against the interrupt.
 *
 * After the CR write that starts a remote DMA the data port is not ready
 * for about 0.5 us, longer while the chip receives a frame: an earlier
 * access reads a wrong word or loses the one written (measured on a TX-3C,
 * whose IOCHRDY is not connected). The driver waits 1 us.
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/platform_data/rtl8019.h>
#include <linux/platform_device.h>
#include <asm/unaligned.h>

#define EI_SHIFT(x)	(ei_local->reg_offset[x])

static const char version[] = "rtl8019.c: Realtek RTL8019AS on a CPU bus\n";

#define NE_CMD		EI_SHIFT(0x00)
#define NE_DATAPORT	EI_SHIFT(0x10)
#define NE_RESET	EI_SHIFT(0x18)	/* a read, then a write, resets */

#define NESM_START_PG	0x40
#define NESM_STOP_PG	0x80
#define RTL8019_TX_PAGES 12		/* two frames */
#define DMA_SETUP_US	1

#define ei_inb(port)		readb((void __iomem *)(port))
#define ei_outb(val, port)	writeb(val, (void __iomem *)(port))
#define ei_inb_p		ei_inb
#define ei_outb_p		ei_outb

#include "lib8390.c"

static void rtl8019_reset_8390(struct net_device *dev)
{
	struct ei_device *ei_local = netdev_priv(dev);
	unsigned long addr = dev->base_addr;
	unsigned long start = jiffies;

	ei_outb(ei_inb(addr + NE_RESET), addr + NE_RESET);
	ei_status.txing = 0;
	ei_status.dmaing = 0;
	while (!(ei_inb(addr + EN0_ISR) & ENISR_RESET)) {
		if (time_after(jiffies, start + HZ / 50)) {
			netdev_warn(dev, "reset did not complete\n");
			break;
		}
	}
	ei_outb(ENISR_RESET, addr + EN0_ISR);
}

/* Remote DMA of count bytes at offset; the data port is ready on return */
static void rtl8019_dma_start(struct net_device *dev, int offset, int count,
			      u8 cmd)
{
	struct ei_device *ei_local = netdev_priv(dev);
	unsigned long addr = dev->base_addr;

	ei_outb(E8390_NODMA + E8390_PAGE0 + E8390_START, addr + NE_CMD);
	ei_outb(ENISR_RDC, addr + EN0_ISR);
	ei_outb(count & 0xff, addr + EN0_RCNTLO);
	ei_outb(count >> 8, addr + EN0_RCNTHI);
	ei_outb(offset & 0xff, addr + EN0_RSARLO);
	ei_outb(offset >> 8, addr + EN0_RSARHI);
	ei_outb(cmd + E8390_START, addr + NE_CMD);
	udelay(DMA_SETUP_US);
}

static void rtl8019_dma_end(struct net_device *dev)
{
	struct ei_device *ei_local = netdev_priv(dev);
	unsigned long addr = dev->base_addr;
	unsigned long start = jiffies;

	while (!(ei_inb(addr + EN0_ISR) & ENISR_RDC)) {
		if (time_after(jiffies, start + HZ / 50)) {
			netdev_warn(dev, "remote DMA timeout\n");
			rtl8019_reset_8390(dev);
			__NS8390_init(dev, 1);
			return;
		}
	}
	ei_outb(ENISR_RDC, addr + EN0_ISR);
}

/* count bytes, rounded up to even, at offset into buf */
static void rtl8019_read(struct net_device *dev, int offset, void *buf,
			 int count)
{
	struct ei_device *ei_local = netdev_priv(dev);
	void __iomem *data = (void __iomem *)(dev->base_addr + NE_DATAPORT);
	u16 *p = buf;
	int n;

	rtl8019_dma_start(dev, offset, ALIGN(count, 2), E8390_RREAD);
	if (IS_ALIGNED((unsigned long)buf, 2)) {
		readsw(data, buf, ALIGN(count, 2) / 2);
	} else {
		for (n = 0; n < count; n += 2)
			put_unaligned(readw(data), p++);
	}
	rtl8019_dma_end(dev);
}

static void rtl8019_get_8390_hdr(struct net_device *dev,
				 struct e8390_pkt_hdr *hdr, int ring_page)
{
	rtl8019_read(dev, ring_page << 8, hdr, sizeof(*hdr));
	le16_to_cpus(&hdr->count);
}

/* From the receive ring, which wraps at the stop page */
static void rtl8019_block_input(struct net_device *dev, int count,
				struct sk_buff *skb, int ring_offset)
{
	struct ei_device *ei_local = netdev_priv(dev);
	int first = (ei_local->stop_page << 8) - ring_offset;

	if (count <= first) {
		rtl8019_read(dev, ring_offset, skb->data, count);
	} else {
		rtl8019_read(dev, ring_offset, skb->data, first);
		rtl8019_read(dev, ei_local->rx_start_page << 8,
			     skb->data + first, count - first);
	}
}

static void rtl8019_block_output(struct net_device *dev, int count,
				 const unsigned char *buf, const int start_page)
{
	struct ei_device *ei_local = netdev_priv(dev);
	void __iomem *data = (void __iomem *)(dev->base_addr + NE_DATAPORT);
	int n;

	rtl8019_dma_start(dev, start_page << 8, ALIGN(count, 2), E8390_RWRITE);
	if (IS_ALIGNED((unsigned long)buf, 2)) {
		writesw(data, buf, ALIGN(count, 2) / 2);
	} else {
		for (n = 0; n < count; n += 2)
			writew(buf[n] | (n + 1 < count ? buf[n + 1] << 8 : 0),
			       data);
	}
	rtl8019_dma_end(dev);
}

static const struct net_device_ops rtl8019_netdev_ops = {
	.ndo_open		= __ei_open,
	.ndo_stop		= __ei_close,
	.ndo_start_xmit		= __ei_start_xmit,
	.ndo_tx_timeout		= __ei_tx_timeout,
	.ndo_get_stats		= __ei_get_stats,
	.ndo_set_rx_mode	= __ei_set_multicast_list,
	.ndo_validate_addr	= eth_validate_addr,
	.ndo_set_mac_address	= eth_mac_addr,
#ifdef CONFIG_NET_POLL_CONTROLLER
	.ndo_poll_controller	= __ei_poll,
#endif
};

static int rtl8019_probe(struct platform_device *pdev)
{
	struct rtl8019_platform_data *pdata = dev_get_platdata(&pdev->dev);
	struct ei_device *ei_local;
	struct net_device *dev;
	struct resource *mem;
	void __iomem *base;
	u32 *offsets;
	int i, irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	base = devm_platform_get_and_ioremap_resource(pdev, 0, &mem);
	if (IS_ERR(base))
		return PTR_ERR(base);

	dev = ____alloc_ei_netdev(0);
	if (!dev)
		return -ENOMEM;
	SET_NETDEV_DEV(dev, &pdev->dev);
	platform_set_drvdata(pdev, dev);
	ei_local = netdev_priv(dev);

	offsets = devm_kcalloc(&pdev->dev, 0x20, sizeof(*offsets), GFP_KERNEL);
	if (!offsets) {
		ret = -ENOMEM;
		goto err;
	}
	for (i = 0; i < 0x20; i++)
		offsets[i] = i << (pdata ? pdata->reg_shift : 0);
	ei_local->reg_offset = offsets;

	dev->irq = irq;
	dev->base_addr = (unsigned long)base;
	rtl8019_reset_8390(dev);
	if (ei_inb(dev->base_addr + EI_SHIFT(0x0a)) != 'P' ||
	    ei_inb(dev->base_addr + EI_SHIFT(0x0b)) != 'p') {
		dev_err(&pdev->dev, "no RTL8019AS at %pR\n", mem);
		ret = -ENODEV;
		goto err;
	}
	ei_outb(0x49, dev->base_addr + EN0_DCFG);	/* word transfers */

	if (pdata && is_valid_ether_addr(pdata->mac_addr))
		eth_hw_addr_set(dev, pdata->mac_addr);
	else
		eth_hw_addr_random(dev);

	ei_local->name = "rtl8019";
	ei_local->word16 = 1;
	ei_local->tx_start_page = NESM_START_PG;
	ei_local->rx_start_page = NESM_START_PG + RTL8019_TX_PAGES;
	ei_local->stop_page = NESM_STOP_PG;
	ei_local->reset_8390 = rtl8019_reset_8390;
	ei_local->block_input = rtl8019_block_input;
	ei_local->block_output = rtl8019_block_output;
	ei_local->get_8390_hdr = rtl8019_get_8390_hdr;
	dev->netdev_ops = &rtl8019_netdev_ops;
	__NS8390_init(dev, 0);

	ret = devm_request_irq(&pdev->dev, irq, __ei_interrupt, 0, dev_name(&pdev->dev),
			       dev);
	if (ret)
		goto err;
	ret = register_netdev(dev);
	if (ret)
		goto err;

	netdev_info(dev, "RTL8019AS at %pR, irq %d, %pM\n", mem, irq,
		    dev->dev_addr);

	return 0;

err:
	free_netdev(dev);
	return ret;
}

static int rtl8019_remove(struct platform_device *pdev)
{
	struct net_device *dev = platform_get_drvdata(pdev);

	unregister_netdev(dev);
	free_netdev(dev);

	return 0;
}

static struct platform_driver rtl8019_driver = {
	.driver = {
		.name	= "rtl8019",
	},
	.probe	= rtl8019_probe,
	.remove	= rtl8019_remove,
};
module_platform_driver(rtl8019_driver);

MODULE_DESCRIPTION("Realtek RTL8019AS on a CPU bus");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:rtl8019");
