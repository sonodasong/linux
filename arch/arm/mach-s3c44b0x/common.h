/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __MACH_S3C44B0X_COMMON_H
#define __MACH_S3C44B0X_COMMON_H

#include <linux/reboot.h>

void __init s3c44b0x_init_irq(void);
void __init s3c44b0x_init_time(unsigned long xtal);
void s3c44b0x_restart(enum reboot_mode mode, const char *cmd);
void __init s3c44b0x_cache_init(void);
void s3c44b0x_cache_inv_range(unsigned long start, unsigned long end);
void __init s3c44b0x_add_uart(int port);
void __init s3c44b0x_init_gpio(void);

#endif
