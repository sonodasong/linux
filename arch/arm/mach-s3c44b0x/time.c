// SPDX-License-Identifier: GPL-2.0
/*
 * S3C44B0X clock and tick: MCLK (core and peripherals) from the PLL, the
 * UART clocks for samsung_tty, PWM timer 5 (no output pin) as the clock
 * event (periodic, or one-shot for high resolution timers) and timer 4 free
 * running as the clock source and sched_clock, both at 1 MHz (they share
 * prescaler 2). Timer 4's 16 bits wrap every 65 ms: the tick (periodic, or
 * the high resolution timer in its place) reads it well within that.
 */

#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#include <linux/clockchips.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/sched_clock.h>

#include "common.h"
#include "s3c44b0x.h"

#define TIMER_RATE		1000000

#define TCFG0_PRESCALER2	GENMASK(23, 16)	/* timers 4 and 5 */
#define TCFG1_MUX4		GENMASK(19, 16)	/* 0: 1/2 */
#define TCFG1_MUX5		GENMASK(23, 20)
#define TCON5_START		BIT(24)
#define TCON5_UPDATE		BIT(25)
#define TCON5_RELOAD		BIT(26)
#define TCON5_ALL		(TCON5_START | TCON5_UPDATE | TCON5_RELOAD)
#define TCON4_START		BIT(20)
#define TCON4_UPDATE		BIT(21)
#define TCON4_RELOAD		BIT(23)
#define TCON4_ALL		(GENMASK(23, 20))

/* Fpllo = m * Fin / (p * 2^s), m = MDIV + 8, p = PDIV + 2, s = SDIV */
static unsigned long __init s3c44b0x_mclk(unsigned long xtal)
{
	u32 con = readl(S3C44B0X_PLLCON);
	u64 m = ((con >> 12) & 0xff) + 8;
	u32 p = ((con >> 4) & 0x3f) + 2;
	u32 s = con & 0x3;

	return div_u64(m * xtal, p << s);
}

static u64 notrace s3c44b0x_read_sched_clock(void)
{
	return ~readl(S3C44B0X_TCNTO4) & 0xffff;
}

/* Timer 4 counts down from 0xffff and reloads */
static void __init s3c44b0x_clocksource_init(void)
{
	u32 tcon = readl(S3C44B0X_TCON) & ~TCON4_ALL;

	writel(0xffff, S3C44B0X_TCNTB4);
	writel(tcon | TCON4_UPDATE, S3C44B0X_TCON);
	writel(tcon | TCON4_RELOAD | TCON4_START, S3C44B0X_TCON);

	clocksource_mmio_init(S3C44B0X_TCNTO4, "s3c44b0x-timer4", TIMER_RATE,
			      300, 16, clocksource_mmio_readl_down);
	sched_clock_register(s3c44b0x_read_sched_clock, 16, TIMER_RATE);
}

static int s3c44b0x_timer_shutdown(struct clock_event_device *evt)
{
	writel(readl(S3C44B0X_TCON) & ~TCON5_ALL, S3C44B0X_TCON);

	return 0;
}

/*
 * Counts down from TCNTB5 to 0, TCNTB5 + 1 ticks, and interrupts; then
 * again from TCNTB5 (reload) or stops
 */
static void s3c44b0x_timer_start(unsigned long ticks, bool reload)
{
	u32 tcon = readl(S3C44B0X_TCON) & ~TCON5_ALL;

	writel(ticks - 1, S3C44B0X_TCNTB5);
	writel(tcon | TCON5_UPDATE, S3C44B0X_TCON);
	writel(tcon | (reload ? TCON5_RELOAD : 0) | TCON5_START, S3C44B0X_TCON);
}

static int s3c44b0x_timer_set_periodic(struct clock_event_device *evt)
{
	s3c44b0x_timer_start(DIV_ROUND_CLOSEST(TIMER_RATE, HZ), true);

	return 0;
}

/*
 * The core's rounding may ask for fewer ticks than its minimum, 2 (so
 * TCNTB5 is never 0)
 */
static int s3c44b0x_timer_set_next_event(unsigned long ticks,
					 struct clock_event_device *evt)
{
	s3c44b0x_timer_start(max(ticks, 2UL), false);

	return 0;
}

static struct clock_event_device s3c44b0x_clockevent = {
	.name			= "s3c44b0x-timer5",
	.features		= CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT,
	.rating			= 200,
	.set_state_shutdown	= s3c44b0x_timer_shutdown,
	.set_state_periodic	= s3c44b0x_timer_set_periodic,
	.set_state_oneshot	= s3c44b0x_timer_shutdown,
	.set_state_oneshot_stopped = s3c44b0x_timer_shutdown,
	.set_next_event		= s3c44b0x_timer_set_next_event,
	.tick_resume		= s3c44b0x_timer_shutdown,
};

static irqreturn_t s3c44b0x_timer_interrupt(int irq, void *dev_id)
{
	struct clock_event_device *evt = dev_id;

	evt->event_handler(evt);

	return IRQ_HANDLED;
}

void __init s3c44b0x_init_time(unsigned long xtal)
{
	unsigned long mclk = s3c44b0x_mclk(xtal);
	struct clk_hw *hw;
	u32 prescaler = mclk / 2 / TIMER_RATE - 1;

	hw = clk_hw_register_fixed_rate(NULL, "mclk", NULL, 0, mclk);
	if (IS_ERR(hw))
		panic("S3C44B0X: no MCLK\n");
	/* samsung_tty: the controller clock and baud clock 0 (UCON 0) */
	clk_hw_register_clkdev(hw, "uart", NULL);
	clk_hw_register_clkdev(hw, "clk_uart_baud0", NULL);
	/* other peripherals (the SIO) */
	clk_hw_register_clkdev(hw, "mclk", NULL);
	pr_info("S3C44B0X: MCLK %lu MHz\n", mclk / 1000000);

	writel((readl(S3C44B0X_TCFG0) & ~TCFG0_PRESCALER2) | (prescaler << 16),
	       S3C44B0X_TCFG0);
	writel(readl(S3C44B0X_TCFG1) & ~(TCFG1_MUX4 | TCFG1_MUX5), S3C44B0X_TCFG1);
	s3c44b0x_clocksource_init();
	s3c44b0x_timer_shutdown(&s3c44b0x_clockevent);

	if (request_irq(IRQ_TIMER5, s3c44b0x_timer_interrupt, IRQF_TIMER,
			"timer5", &s3c44b0x_clockevent))
		panic("S3C44B0X: no timer interrupt\n");
	s3c44b0x_clockevent.cpumask = cpumask_of(0);
	clockevents_config_and_register(&s3c44b0x_clockevent, TIMER_RATE, 2,
					0x10000);
}
