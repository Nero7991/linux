/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Call a function with three arguments on a private stack.
 *
 * long s31r_call_on_stack(void *fn, long a0, long a1, long a2, void *stack_top)
 */
#include <linux/linkage.h>
#include <asm/asm.h>

SYM_FUNC_START(s31r_call_on_stack)
	addi	a4, a4, -16
	sw	ra, 12(a4)
	sw	s0, 8(a4)
	mv	s0, sp
	mv	sp, a4
	mv	t0, a0
	mv	a0, a1
	mv	a1, a2
	mv	a2, a3
	jalr	t0
	mv	t1, sp
	mv	sp, s0
	lw	ra, 12(t1)
	lw	s0, 8(t1)
	ret
SYM_FUNC_END(s31r_call_on_stack)
