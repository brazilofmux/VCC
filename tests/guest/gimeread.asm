* Reads of GIME registers that the chip does not drive. Bits the GIME leaves
* alone come back as whatever the CPU last had on the bus: with ,X and 8 bit
* offsets the opcode after the reading instruction, else the byte at $FFFF, $1B,
* on a 1987 and 0 on a 1986. $FF98 is not readable at all; $FFB0
* drives only its low six bits. Each read is followed by a different opcode,
* runs 3000 times so that it is compiled, and counts its wrong answers.
* Prints one line of eight counts, all 0 when right, after a G, and what a load
* of $FF80, where there is no register, gives: tests/gimeread.sh knows that.
OUTCH   equ     $A002
OUTNUM  equ     $BDCC
        org     $3000
start   pshs    cc,dp
        orcc    #$50
        lda     $FF80
        sta     dead
        sta     dead+1
        lda     $FFB0
        anda    #$3F
        sta     savep
        lda     #$05
        sta     $FFB0
        ldx     #counts
        ldb     #16
clr     clr     ,x+
        decb
        bne     clr
        lda     #$FF
        tfr     a,dp
        setdp   $FF
        ldy     #3000
loop    ldu     #counts
* 0: unreadable, extended, next opcode NOP
        lda     $FF98
        nop
        cmpa    >dead
        lbsr    tally
* 1: unreadable, 8 bit offset, next opcode CMPB immediate ($C1)
        ldx     #$FF78
        lda     <$20,x
        cmpb    #0
        cmpa    #$C1
        lbsr    tally
* 2: unreadable, direct page, next opcode TSTB
        lda     <$FF98
        tstb
        cmpa    >dead
        lbsr    tally
* 3: unreadable, indexed, next opcode NOP
        ldx     #$FF98
        lda     ,x
        nop
        cmpa    #$12
        lbsr    tally
* 4: palette, extended, next opcode CMPB immediate
        lda     $FFB0
        cmpb    #0
        cmpa    #$05
        lbsr    tally
* 5: palette, direct page, next opcode TSTB
        lda     <$FFB0
        tstb
        cmpa    #$05
        lbsr    tally
* 6: palette, B, indexed, next opcode CMPB immediate ($C1)
        ldx     #$FFB0
        ldb     ,x
        cmpb    #$C5
        lbsr    tally
* 7: unreadable, both halves of a 16-bit read, next opcode NOP
        ldd     $FF98
        nop
        cmpd    >dead
        lbsr    tally
        leay    -1,y
        lbne    loop
        lda     savep
        sta     $FFB0
        puls    cc,dp
        setdp   0
        lda     #'G
        jsr     [OUTCH]
        ldu     #counts
        lda     #8
        sta     rows
row     ldd     ,u++
        pshs    u
        jsr     OUTNUM
        puls    u
        lda     #' 
        jsr     [OUTCH]
        dec     rows
        bne     row
        clra
        ldb     dead
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        rts
* Z clear: one more wrong answer. U steps to the next count.
tally   beq     good
        ldd     ,u
        addd    #1
        std     ,u
good    leau    2,u
        rts
savep   fcb     0
dead    fdb     0
rows    fcb     0
counts  rmb     16
        end     start
