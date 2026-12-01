// SPDX-License-Identifier: GPL-2.0
/*
 * S3C44B0X GPIO: ports C, D, E and G, whose pins have 2-bit fields in
 * PCONx (00 input, 01 output, else a function) and a bit in PDATx. Ports A,
 * B and F are laid out differently and not covered. The chips are named
 * GPC, GPD, GPE and GPG for GPIO lookup tables.
 *
 * Every read-modify-write takes one lock and works on the register itself,
 * without a shadow: pins of one port serve different drivers (on the TX-3C,
 * port C has the NAND chip select and the LEDs).
 */

#include <linux/gpio/driver.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/spinlock.h>

#include "common.h"
#include "s3c44b0x.h"

#define PCON	0x0
#define PDAT	0x4

#define PCON_MASK(n)	(3 << (2 * (n)))
#define PCON_OUTPUT(n)	(1 << (2 * (n)))

struct s3c44b0x_port {
	struct gpio_chip chip;
	void __iomem *base;
};

static DEFINE_SPINLOCK(s3c44b0x_gpio_lock);

static void s3c44b0x_gpio_update(void __iomem *reg, u32 mask, u32 val)
{
	unsigned long flags;

	spin_lock_irqsave(&s3c44b0x_gpio_lock, flags);
	writel((readl(reg) & ~mask) | val, reg);
	spin_unlock_irqrestore(&s3c44b0x_gpio_lock, flags);
}

static int s3c44b0x_gpio_get(struct gpio_chip *chip, unsigned int offset)
{
	struct s3c44b0x_port *port = gpiochip_get_data(chip);

	return !!(readl(port->base + PDAT) & BIT(offset));
}

static void s3c44b0x_gpio_set(struct gpio_chip *chip, unsigned int offset,
			      int value)
{
	struct s3c44b0x_port *port = gpiochip_get_data(chip);

	s3c44b0x_gpio_update(port->base + PDAT, BIT(offset),
			     value ? BIT(offset) : 0);
}

static int s3c44b0x_gpio_get_direction(struct gpio_chip *chip,
				       unsigned int offset)
{
	struct s3c44b0x_port *port = gpiochip_get_data(chip);
	u32 con = readl(port->base + PCON) & PCON_MASK(offset);

	return con == PCON_OUTPUT(offset) ? GPIO_LINE_DIRECTION_OUT :
					    GPIO_LINE_DIRECTION_IN;
}

static int s3c44b0x_gpio_direction_input(struct gpio_chip *chip,
					 unsigned int offset)
{
	struct s3c44b0x_port *port = gpiochip_get_data(chip);

	s3c44b0x_gpio_update(port->base + PCON, PCON_MASK(offset), 0);
	return 0;
}

/* The level first: the pin starts driving it */
static int s3c44b0x_gpio_direction_output(struct gpio_chip *chip,
					  unsigned int offset, int value)
{
	struct s3c44b0x_port *port = gpiochip_get_data(chip);

	s3c44b0x_gpio_set(chip, offset, value);
	s3c44b0x_gpio_update(port->base + PCON, PCON_MASK(offset),
			     PCON_OUTPUT(offset));
	return 0;
}

#define S3C44B0X_PORT(_name, _base, _ngpio)				\
	{								\
		.chip = {						\
			.label			= _name,		\
			.base			= -1,			\
			.ngpio			= _ngpio,		\
			.get			= s3c44b0x_gpio_get,	\
			.set			= s3c44b0x_gpio_set,	\
			.get_direction		= s3c44b0x_gpio_get_direction, \
			.direction_input	= s3c44b0x_gpio_direction_input, \
			.direction_output	= s3c44b0x_gpio_direction_output, \
		},							\
		.base = S3C44B0X_REG(_base),				\
	}

static struct s3c44b0x_port s3c44b0x_ports[] = {
	S3C44B0X_PORT("GPC", 0x01d20010, 16),
	S3C44B0X_PORT("GPD", 0x01d2001c, 8),
	S3C44B0X_PORT("GPE", 0x01d20028, 9),
	S3C44B0X_PORT("GPG", 0x01d20040, 8),
};

void __init s3c44b0x_init_gpio(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(s3c44b0x_ports); i++)
		WARN_ON(gpiochip_add_data(&s3c44b0x_ports[i].chip,
					  &s3c44b0x_ports[i]));
}
