/*
 * void *memset(void *ap, int c, usize n)
 *
 * Spread the byte through a register and store it eight bytes at a time,
 * unrolled by four.
 */
TEXT memset(SB), $0
	MOVBU	c+XLEN(FP), R9
	MOV	n+(2*XLEN)(FP), R10
	MOV	RARG, R16		/* memset returns ap */
	BEQ	R10, ret

	MOV	R9, R12
	SLL	$8, R12
	OR	R12, R9
	MOV	R9, R12
	SLL	$16, R12
	OR	R12, R9
	MOV	R9, R12
	SLL	$32, R12
	OR	R12, R9

	MOV	$32, R11
s32:
	BLTU	R11, R10, s8		/* fewer than 32 left? */
	MOV	R9, (RARG)
	MOV	R9, 8(RARG)
	MOV	R9, 16(RARG)
	MOV	R9, 24(RARG)
	ADD	$32, RARG
	SUB	$32, R10
	JMP	s32
s8:
	MOV	$8, R11
s8loop:
	BLTU	R11, R10, s1
	MOV	R9, (RARG)
	ADD	$8, RARG
	SUB	$8, R10
	JMP	s8loop
s1:
	BEQ	R10, ret
s1loop:
	MOVB	R9, (RARG)
	ADD	$1, RARG
	SUB	$1, R10
	BNE	R10, s1loop
ret:
	MOV	R16, RARG
	RET
