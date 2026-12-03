// SPDX-License-Identifier: GPL-2.0
/*
 * S3C44B0X interrupt controller, non-vectored IRQ mode: I_ISPR holds the
 * pending source being served (one bit), writing it to I_ISPC acknowledges
 * it. EINT0-3 take their trigger from EXTINT. INTPND shows the pending
 * sources, masked ones too: a driver can poll the pending state of its
 * masked interrupt as a done flag (the SIO has no other).
 *
 * Masking loses nothing, so the sources are handled as level ones: masked
 * from the acknowledge until the handler is done, also a handler in a
 * thread (threadirqs, PREEMPT_RT). A source that requests while its cause
 * lasts, such as the UART's transmit interrupt in level mode, would else
 * interrupt over and over before its thread could run, until the core
 * disabled it as spurious.
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <asm/exception.h>

#include "common.h"
#include "s3c44b0x.h"

#define INTCON_NONVECTORED	BIT(2)	/* and IRQ on (bit 1 0) */
#define INTCON_FIQ_OFF		BIT(0)
#define INTMSK_GLOBAL		BIT(26)

#define EINT0_HWIRQ		25

static void s3c44b0x_irq_mask(struct irq_data *d)
{
	writel(readl(S3C44B0X_INTMSK) | BIT(d->hwirq), S3C44B0X_INTMSK);
}

static void s3c44b0x_irq_unmask(struct irq_data *d)
{
	writel(readl(S3C44B0X_INTMSK) & ~BIT(d->hwirq), S3C44B0X_INTMSK);
}

static void s3c44b0x_irq_ack(struct irq_data *d)
{
	writel(BIT(d->hwirq), S3C44B0X_I_ISPC);
}

/* EINT0-3 only: hwirq 25-22, EXTINT bits 0-2, 4-6, 8-10, 12-14 */
static int s3c44b0x_irq_set_type(struct irq_data *d, unsigned int type)
{
	unsigned int shift = 4 * (EINT0_HWIRQ - d->hwirq);
	u32 mode;

	if (d->hwirq > EINT0_HWIRQ || d->hwirq < EINT0_HWIRQ - 3)
		return type == IRQ_TYPE_NONE ? 0 : -EINVAL;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_LEVEL_LOW:
		mode = EXTINT_LOW;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		mode = EXTINT_HIGH;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		mode = EXTINT_FALLING;
		break;
	case IRQ_TYPE_EDGE_RISING:
		mode = EXTINT_RISING;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		mode = EXTINT_BOTH;
		break;
	default:
		return -EINVAL;
	}
	writel((readl(S3C44B0X_EXTINT) & ~(7 << shift)) | (mode << shift),
	       S3C44B0X_EXTINT);

	if (type & IRQ_TYPE_LEVEL_MASK)
		irq_set_handler_locked(d, handle_level_irq);
	else
		irq_set_handler_locked(d, handle_edge_irq);

	return 0;
}

static int s3c44b0x_irq_get_irqchip_state(struct irq_data *d,
					  enum irqchip_irq_state which,
					  bool *state)
{
	if (which != IRQCHIP_STATE_PENDING)
		return -EINVAL;

	*state = readl(S3C44B0X_INTPND) & BIT(d->hwirq);
	return 0;
}

/* Only clearing: writing I_ISPC clears a pending bit, masked or not */
static int s3c44b0x_irq_set_irqchip_state(struct irq_data *d,
					  enum irqchip_irq_state which,
					  bool state)
{
	if (which != IRQCHIP_STATE_PENDING || state)
		return -EINVAL;

	writel(BIT(d->hwirq), S3C44B0X_I_ISPC);
	return 0;
}

static struct irq_chip s3c44b0x_irq_chip = {
	.name			= "s3c44b0x",
	.irq_ack		= s3c44b0x_irq_ack,
	.irq_mask		= s3c44b0x_irq_mask,
	.irq_unmask		= s3c44b0x_irq_unmask,
	.irq_set_type		= s3c44b0x_irq_set_type,
	.irq_get_irqchip_state	= s3c44b0x_irq_get_irqchip_state,
	.irq_set_irqchip_state	= s3c44b0x_irq_set_irqchip_state,
};

static struct irq_domain *s3c44b0x_irq_domain;

static void __exception_irq_entry s3c44b0x_handle_irq(struct pt_regs *regs)
{
	u32 pending = readl(S3C44B0X_I_ISPR);

	if (pending)
		generic_handle_domain_irq(s3c44b0x_irq_domain, __ffs(pending));
}

static int s3c44b0x_irq_map(struct irq_domain *d, unsigned int irq,
			    irq_hw_number_t hw)
{
	irq_set_chip_and_handler(irq, &s3c44b0x_irq_chip, handle_level_irq);
	irq_modify_status(irq, IRQ_NOREQUEST | IRQ_NOPROBE, IRQ_LEVEL);

	return 0;
}

static const struct irq_domain_ops s3c44b0x_irq_ops = {
	.map	= s3c44b0x_irq_map,
	.xlate	= irq_domain_xlate_onecell,
};

void __init s3c44b0x_init_irq(void)
{
	/* All masked and cleared, IRQ mode, then the global mask off */
	writel(INTMSK_GLOBAL | GENMASK(S3C44B0X_NR_IRQS - 1, 0),
	       S3C44B0X_INTMSK);
	writel(0, S3C44B0X_INTMOD);
	writel(GENMASK(S3C44B0X_NR_IRQS - 1, 0), S3C44B0X_I_ISPC);
	writel(INTCON_NONVECTORED | INTCON_FIQ_OFF, S3C44B0X_INTCON);

	irq_alloc_descs(S3C44B0X_IRQ_BASE, S3C44B0X_IRQ_BASE,
			S3C44B0X_NR_IRQS, 0);
	s3c44b0x_irq_domain = irq_domain_add_legacy(NULL, S3C44B0X_NR_IRQS,
						    S3C44B0X_IRQ_BASE, 0,
						    &s3c44b0x_irq_ops, NULL);
	writel(GENMASK(S3C44B0X_NR_IRQS - 1, 0), S3C44B0X_INTMSK);
	set_handle_irq(s3c44b0x_handle_irq);
}
