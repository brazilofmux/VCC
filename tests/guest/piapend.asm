* PIA0: interrupt switched on with its flag already set. Prints for hsync ($FF01)
* and field sync ($FF03): 1 if the interrupt comes at once, else 0; then the
* same after switching it off and on again.
OUTCH   equ     $A002
        org     $3000
start   pshs    cc
        orcc    #$50
        lda     $FEF7
        ldx     $FEF8
        pshs    a,x
        lda     $FF01
        ldb     $FF03
        pshs    d
        lda     #$7E
        sta     $FEF7
        ldx     #irq
        stx     $FEF8
        ldx     #$FF00
        bsr     one
        ldx     #$FF02
        bsr     one
        puls    d
        sta     $FF01
        stb     $FF03
        lda     $FF00
        lda     $FF02
        puls    a,x
        sta     $FEF7
        stx     $FEF8
        puls    cc
        lda     #'P
        jsr     [OUTCH]
        lda     r1
        bsr     dig
        lda     r1+1
        bsr     dig
        lda     #13
        jmp     [OUTCH]
dig     adda    #'0
        jmp     [OUTCH]
one     lda     $FF01
        anda    #$FE
        sta     $FF01
        lda     $FF03
        anda    #$FE
        sta     $FF03
        lda     ,x
w       lda     1,x             wait for its flag
        bpl     w
        clr     got
        lda     1,x
        ora     #1
        sta     1,x             on, with the flag set
        andcc   #$EF
        nop
        nop
        nop
        nop
        orcc    #$50
        ldu     rp
        lda     got
        sta     ,u+
        stu     rp
        rts
irq     inc     got
        lda     $FF00
        lda     $FF02
        rti
got     fcb     0
r1      fcb     0,0
rp      fdb     r1
        end     start
