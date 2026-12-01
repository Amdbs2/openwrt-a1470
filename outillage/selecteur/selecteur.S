/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Bank selector for the Apple AirPort Time Capsule A1470 (BCM53018).
 *
 * Used when there is no serial console (ADR 0005). The footer of the
 * primary bank is invalid, so Apple's CFE ("airboot auto") copies the
 * whole secondary bank to RAM (0x8C000000) and jumps to offset 0, MMU and
 * D-cache off, interrupts masked. This selector sits at offset 0 of the
 * secondary bank, which also holds a copy of the Apple bank and a Linux
 * kernel blob (zImage with appended DTB, initramfs inside).
 *
 * A window of win_ticks opens at entry, during which the green LED blinks.
 * Without a press, the default system starts (header word 0x3c). If the
 * reset button (GPIO 22, active low, the register the CFE itself reads) is
 * held for hold_ticks during the window, the other system starts.
 *
 * Apple: all registers are restored and control goes to the copy of the
 * Apple bank, in place: its head is position independent.
 *
 * Linux: the kernel blob is copied to low RAM and started with r0 = 0,
 * r1 = ~0, r2 = 0, like the plain head (head.S in the OpenWrt tree).
 *
 * Time base: the Cortex-A9 cycle counter with the divide-by-64 bit, so
 * 15.625 MHz at 1 GHz. If the counter does not run, the green LED does not
 * blink, an iteration cap ends the window (default system), and the other
 * system is still reachable by holding the button for hold_iter loop turns
 * (several seconds).
 *
 * The code is position independent. Nothing of Apple's or Broadcom's code
 * is in this file. Header (little endian words), filled in by construit.py:
 *   0x00  branch to entry
 *   0x04  magic "A14S"
 *   0x08  kernel blob offset          0x0c  kernel blob size
 *   0x10  kernel blob load address    0x14  0 (no sysupgrade on this image)
 *   0x18  Apple copy offset           0x1c  Apple copy length (multiple of 4)
 *   0x20  unused (8 bytes)            0x28  bank size (unused)
 *   0x2c  window, in ticks            0x30  hold time, in ticks
 *   0x34  iteration cap of the window
 *   0x38  hold time in loop turns, when the cycle counter is dead
 *   0x3c  system started without the button: 0 = Apple, 1 = Linux
 */

#define CC_BASE		0x18000000	/* ChipCommon */
#define CC_GPIOIN	0x60
#define CC_GPIOOUT	0x64
#define CC_GPIOOUTEN	0x68
#define LED_AMBER	(1 << 10)	/* active low, not yet confirmed */
#define LED_GREEN	(1 << 11)	/* active low, not yet confirmed */
#define BTN_RESET	(1 << 22)	/* active low */

#define UART0_BASE	0x18000300	/* 8250, reg-shift 0 */
#define UART_LSR	5
#define UART_LSR_THRE	0x20


#define PMCR_E		(1 << 0)
#define PMCR_C		(1 << 2)
#define PMCR_D		(1 << 3)
#define PMCR_DP		(1 << 5)
#define PMCNT_C		(1 << 31)

	.syntax unified
	.arm
	.text
	.global	_start

_start:
	b	entry
	.ascii	"A14S"
blob_off:
	.word	0
blob_size:
	.word	0
load_addr:
	.word	0x01000000
body_len:
	.word	0
apple_off:
	.word	0
apple_len:
	.word	0
apple_foot:
	.word	0, 0
bank_size:
	.word	0x00e00000
win_ticks:
	.word	125000000		/* 8 s at 1 GHz / 64 */
hold_ticks:
	.word	4687500			/* 0.3 s */
iter_cap:
	.word	0x20000000
hold_iter:
	.word	0x02000000
default_os:
	.word	0			/* 0 = Apple, 1 = Linux */

save_regs:
	.space	15 * 4			/* r0-r12, sp, lr as left by the CFE */
save_base:
	.word	0			/* address this image was started at */
save_gpio:
	.word	0, 0			/* gpioout, gpioouten */
save_pmu:
	.word	0, 0			/* PMCR, PMCNTENSET */

entry:
	str	r0, save_regs
	adr	r0, save_regs + 4
	stmia	r0, {r1-r12, sp, lr}
	adr	r4, _start
	str	r4, save_base

	ldr	r12, =CC_BASE
	ldr	r0, [r12, #CC_GPIOOUT]
	str	r0, save_gpio
	ldr	r0, [r12, #CC_GPIOOUTEN]
	str	r0, save_gpio + 4

	/* Cycle counter: enable, reset, divide by 64 */
	mrc	p15, 0, r0, c9, c12, 0		/* PMCR */
	str	r0, save_pmu
	mrc	p15, 0, r1, c9, c12, 1		/* PMCNTENSET */
	str	r1, save_pmu + 4
	orr	r0, r0, #(PMCR_E | PMCR_C | PMCR_D)
	bic	r0, r0, #PMCR_DP
	mcr	p15, 0, r0, c9, c12, 0
	mov	r0, #PMCNT_C
	mcr	p15, 0, r0, c9, c12, 1
	isb
	mrc	p15, 0, r5, c9, c13, 0		/* PMCCNTR at window start */

	ldr	r6, win_ticks
	ldr	r7, hold_ticks
	ldr	r8, iter_cap
	mvn	r9, #0				/* press start, ~0 = released */
	mov	r10, #0				/* consecutive pressed turns */
	ldr	r11, hold_iter

	ldr	r0, [r12, #CC_GPIOOUTEN]
	orr	r0, r0, #(LED_AMBER | LED_GREEN)
	str	r0, [r12, #CC_GPIOOUTEN]

window:
	mrc	p15, 0, r4, c9, c13, 0
	sub	r4, r4, r5			/* ticks since window start */
	cmp	r4, r6
	bhs	go_default
	subs	r8, r8, #1
	beq	go_default

	/* amber off, green blinking (about 3.7 Hz) */
	ldr	r0, [r12, #CC_GPIOOUT]
	orr	r0, r0, #LED_AMBER
	tst	r4, #(1 << 21)
	orrne	r0, r0, #LED_GREEN
	biceq	r0, r0, #LED_GREEN
	str	r0, [r12, #CC_GPIOOUT]

	ldr	r0, [r12, #CC_GPIOIN]
	tst	r0, #BTN_RESET
	mvnne	r9, #0				/* released */
	movne	r10, #0
	bne	window
	add	r10, r10, #1
	cmp	r10, r11
	bhs	go_other
	cmn	r9, #1
	moveq	r9, r4				/* just pressed */
	beq	window
	sub	r0, r4, r9
	cmp	r0, r7
	blo	window

go_other:					/* button held */
	ldr	r0, default_os
	cmp	r0, #0
	bne	go_apple
	b	go_linux

go_default:					/* window over, no press */
	ldr	r0, default_os
	cmp	r0, #0
	bne	go_linux
	b	go_apple

/* ---- Apple path ------------------------------------------------------ */

/*
 * Apple's head is position independent: it finds its own address, copies
 * itself to its link address and reads the compressed kernel that follows
 * it. So it is started where the CFE loaded it, inside this bank image.
 *
 * Nothing is copied over code that has already run. The first version of
 * this selector moved the Apple data to the start of the image and jumped
 * there; on the real board that hung, most likely on stale lines of the
 * L2 cache, which the CFE leaves enabled (seen on 2026-11-19).
 */
go_apple:
	ldr	r0, save_gpio
	str	r0, [r12, #CC_GPIOOUT]
	ldr	r0, save_gpio + 4
	str	r0, [r12, #CC_GPIOOUTEN]

	ldr	r0, save_pmu + 4
	tst	r0, #PMCNT_C
	moveq	r1, #PMCNT_C
	mcreq	p15, 0, r1, c9, c12, 2		/* PMCNTENCLR */
	ldr	r0, save_pmu
	mcr	p15, 0, r0, c9, c12, 0
	isb

	ldr	r0, save_base
	ldr	r1, apple_off
	add	r0, r0, r1
	str	r0, apple_entry

	adr	r0, save_regs
	ldmia	r0, {r0-r12, sp, lr}
	ldr	pc, apple_entry

apple_entry:
	.word	0

/* ---- Linux path ------------------------------------------------------ */

go_linux:
	cpsid	aif

	/* MMU, D-cache and branch prediction off (already off per CFE) */
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #(1 << 0)		/* M */
	bic	r0, r0, #(1 << 2)		/* C */
	bic	r0, r0, #(1 << 11)		/* Z */
	mcr	p15, 0, r0, c1, c0, 0
	isb

	/* LED: amber on, green off */
	ldr	r0, =LED_GREEN
	ldr	r1, =LED_AMBER
	bl	set_leds

	adr	r0, msg_head
	bl	puts

	adr	r4, _start
	ldr	r5, blob_off
	add	r5, r4, r5			/* source */
	ldr	r6, blob_size			/* bytes */
	ldr	r7, load_addr			/* destination */
	mov	r8, r7

	/* Copy, 32 bytes per iteration, size rounded up */
	add	r6, r6, #31
	bic	r6, r6, #31
4:	ldmia	r5!, {r0-r3, r9-r12}
	stmia	r8!, {r0-r3, r9-r12}
	subs	r6, r6, #32
	bgt	4b

	adr	r0, msg_jump
	bl	puts

	/* LED: green on, amber off */
	ldr	r0, =LED_AMBER
	ldr	r1, =LED_GREEN
	bl	set_leds

	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0		/* ICIALLU */
	mcr	p15, 0, r0, c7, c5, 6		/* BPIALL */
	dsb
	isb

	mov	r0, #0
	mvn	r1, #0
	mov	r2, #0
	bx	r7

/*
 * set_leds: r0 = mask to switch off (drive high), r1 = mask to switch on
 * (drive low). Both pins are made outputs. Clobbers r2, r3, r12.
 */
set_leds:
	ldr	r12, =CC_BASE
	ldr	r2, [r12, #CC_GPIOOUT]
	orr	r2, r2, r0
	bic	r2, r2, r1
	str	r2, [r12, #CC_GPIOOUT]
	ldr	r3, [r12, #CC_GPIOOUTEN]
	orr	r3, r3, r0
	orr	r3, r3, r1
	str	r3, [r12, #CC_GPIOOUTEN]
	bx	lr

/*
 * puts: r0 = NUL-terminated string. Clobbers r0-r3, r12. The wait for the
 * transmitter is bounded: a silent or absent UART never blocks the boot.
 */
puts:
	ldr	r1, =UART0_BASE
5:	ldrb	r2, [r0], #1
	cmp	r2, #0
	bxeq	lr
	mov	r12, #0x100000
6:	ldrb	r3, [r1, #UART_LSR]
	tst	r3, #UART_LSR_THRE
	bne	7f
	subs	r12, r12, #1
	bne	6b
	bx	lr				/* give up on the message */
7:	strb	r2, [r1]
	b	5b

msg_head:
	.asciz	"\r\nA1470 selector: copying Linux kernel\r\n"
msg_jump:
	.asciz	"A1470 selector: jumping to kernel\r\n"

	.align	2
	.ltorg
	.align	5
