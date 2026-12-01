/* SPDX-License-Identifier: GPL-2.0 */
/*
 * S3C44B0X cache: 8 KB unified, 4 ways of 128 sets of 16-byte lines,
 * write-through, in the CPU wrapper (the ARM7TDMI core has none). Its tag
 * and LRU RAMs are reachable only with the cache off (SYSCFG CM = 00); each
 * set has one LRU word, 16 bytes apart, and writing 0 there marks the 4
 * lines of the set invalid.
 */

#include <linux/linkage.h>
#include <asm/assembler.h>

#define SYSCFG		0x01c00000
#define SYSCFG_CM	0x06
#define LRU		0x10004000
#define SETS_SIZE	0x800		/* 128 sets of 16 bytes */

	.text

/*
 * void s3c44b0x_cache_inv_range(unsigned long start, unsigned long end)
 *
 * Drops the lines of every set that may hold [start, end), so all of them
 * from 2 KB up. Write-through, nothing is lost: any range will do, aligned
 * or not. While the cache is off, a store to SDRAM would leave a stale line
 * behind: IRQs are masked and the loop only writes the LRU RAM.
 */
ENTRY(s3c44b0x_cache_inv_range)
	stmfd	sp!, {r4}
	bic	r0, r0, #0x0f			@ first line
	sub	r1, r1, r0			@ bytes from it
	cmp	r1, #SETS_SIZE
	movhi	r1, #SETS_SIZE
	and	r0, r0, #(SETS_SIZE - 0x10)
	ldr	r2, =LRU
	orr	r0, r0, r2			@ LRU word of the first set
	save_and_disable_irqs_notrace r3
	ldr	r2, =SYSCFG
	ldr	ip, [r2]
	bic	r4, ip, #SYSCFG_CM
	str	r4, [r2]			@ cache off
	mov	r4, #0
1:	str	r4, [r0], #16
	bic	r0, r0, #SETS_SIZE		@ after the last set, the first
	subs	r1, r1, #16
	bhi	1b
	str	ip, [r2]			@ cache back as it was
	restore_irqs_notrace r3
	ldmfd	sp!, {r4}
	ret	lr
ENDPROC(s3c44b0x_cache_inv_range)
