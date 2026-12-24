* Reads of $FF02 around the field sync. One read, 0 to 63 cycles later each
* time, across the moment it comes. How often is its interrupt lost, because
* the read cleared the flag first? For LDA $FF02, TST 2,U and ROL 2,U at 0.89
* and then 1.79 MHz. Then the same after an odd number of fast cycles before
* going slow, which must make no difference. See tests/flagread.sh.
PRINT   equ     $BDCC           D in decimal
CHROUT  equ     $A002

        org     $3000
start   pshs    cc
        orcc    #$50
        lda     $FF01           field sync only
        pshs    a
        anda    #$FE
        sta     $FF01
        lda     $FF03
        pshs    a
        ora     #$01
        sta     $FF03
        lda     $FEF7           catch IRQ
        ldx     $FEF8
        pshs    a,x
        lda     #$7E
        sta     $FEF7
        ldx     #isr
        stx     $FEF8
        ldd     #1866           8 cycle turns, to just before the next one
        std     turns
        bsr     three
        sta     $FFD9
        ldd     #3740
        std     turns
        bsr     three
        sta     $FFD8
        ldd     #1866
        std     turns
        sta     $FFD9
        brn     *               3 cycles
        sta     $FFD8
        bsr     three
        puls    a,x
        sta     $FEF7
        stx     $FEF8
        puls    a
        sta     $FF03
        puls    a
        sta     $FF01
        puls    cc,pc

three   ldd     #$B6FF
        ldx     #$0212
        bsr     scan
        ldd     #$6D42
        ldx     #$1212
        bsr     scan
        ldd     #$6942
        ldx     #$1212
scan    std     read
        stx     read+2
        clr     lost
        clr     cycles
again   clr     got
        ldu     #$FF00
        lda     $FF02
        sync                    masked: only wakes
        lda     $FF02
        andcc   #$EF
        ldx     turns
wait    leax    -1,x
        bne     wait
        ldb     cycles
        lsrb
        bcc     even
        brn     *
        bra     go              9 cycles this way
even    nop
        bra     go              8 this way
go      negb
        ldx     #sled
        jmp     b,x
        fill    $12,32
sled    equ     *
read    lda     $FF02
        nop
        ldx     #60             longer than any that is still to come
rest    leax    -1,x
        bne     rest
        orcc    #$50
        tst     got
        bne     fine
        inc     lost
fine    inc     cycles
        lda     cycles
        cmpa    #64
        blo     again
        clra
        ldb     lost
        jsr     PRINT
        lda     #32
        jmp     [CHROUT]

isr     inc     got
        lda     $FF02
        rti

turns   fdb     0
cycles  fcb     0
got     fcb     0
lost    fcb     0
        end     start
