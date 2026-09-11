/*
 * void *memmove(void *to, void *from, usize n)
 *
 * Eight bytes at a time, unrolled by four.  Misaligned accesses work on
 * the hardware we have at about 1.5 times the cost of aligned ones, so
 * there is no prologue to align the pointers: when they are aligned to
 * start with, which is the usual case, the accesses are aligned too.
 */
TEXT memcpy(SB), 1, $-4
TEXT memmove(SB), $0
	MOV	from+XLEN(FP), R9
	MOV	n+(2*XLEN)(FP), R10
	MOV	RARG, R16		/* both return to */
	BEQ	R10, ret
	BLTU	RARG, R9, mayover	/* from below to: they might overlap */
	JMP	fwd
mayover:
	/*
	 * Copying down defeats the prefetcher, so do it only when the
	 * blocks really do overlap, that is when to is inside from+n.
	 */
	MOV	R9, R17
	ADD	R10, R17
	BLTU	R17, RARG, back
fwd:
	MOV	$32, R11
f32:
	BLTU	R11, R10, f8		/* fewer than 32 left? */
	MOV	(R9), R12
	MOV	8(R9), R13
	MOV	16(R9), R14
	MOV	24(R9), R15
	MOV	R12, (RARG)
	MOV	R13, 8(RARG)
	MOV	R14, 16(RARG)
	MOV	R15, 24(RARG)
	ADD	$32, R9
	ADD	$32, RARG
	SUB	$32, R10
	JMP	f32
f8:
	MOV	$8, R11
f8loop:
	BLTU	R11, R10, f1
	MOV	(R9), R12
	MOV	R12, (RARG)
	ADD	$8, R9
	ADD	$8, RARG
	SUB	$8, R10
	JMP	f8loop
f1:
	BEQ	R10, ret
f1loop:
	MOVBU	(R9), R12
	MOVB	R12, (RARG)
	ADD	$1, R9
	ADD	$1, RARG
	SUB	$1, R10
	BNE	R10, f1loop
ret:
	MOV	R16, RARG
	RET

	/* the blocks may overlap, so work down from the far end */
back:
	ADD	R10, R9
	ADD	R10, RARG
	MOV	$32, R11
b32:
	BLTU	R11, R10, b8
	SUB	$32, R9
	SUB	$32, RARG
	SUB	$32, R10
	MOV	(R9), R12
	MOV	8(R9), R13
	MOV	16(R9), R14
	MOV	24(R9), R15
	MOV	R12, (RARG)
	MOV	R13, 8(RARG)
	MOV	R14, 16(RARG)
	MOV	R15, 24(RARG)
	JMP	b32
b8:
	MOV	$8, R11
b8loop:
	BLTU	R11, R10, b1
	SUB	$8, R9
	SUB	$8, RARG
	SUB	$8, R10
	MOV	(R9), R12
	MOV	R12, (RARG)
	JMP	b8loop
b1:
	BEQ	R10, ret
b1loop:
	SUB	$1, R9
	SUB	$1, RARG
	SUB	$1, R10
	MOVBU	(R9), R12
	MOVB	R12, (RARG)
	BNE	R10, b1loop
	JMP	ret
