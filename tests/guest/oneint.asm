* Timer FIRQs, 100 lines apart, for a fixed count of cycles: 68 of them. The
* handler is short enough to run as one block, and its interrupt must not
* still be in the latch when it returns, or it is entered twice for each.
        org     $3000
start   orcc    #$50
        lda     #$7E
        sta     $010F
        ldx     #h
        stx     $0110
        lda     $FF03
        anda    #$FE
        sta     $FF03
        tst     $FF02
        lda     #$DC
        sta     $FF90
        clr     $FF91
        tst     $FF93
        lda     #$20
        sta     $FF93
        lda     #100
        sta     $FF95
        clr     $FF94
        andcc   #$BF
        ldx     #26200
w       tst     $FF00
        leax    -1,x
        bne     w
        orcc    #$50
        clr     $FF93
        tst     $FF93
        ldd     n
        jsr     $BDCC
        lda     #13
        jsr     [$A002]
        rts
h       inc     n+1
        tst     $FF93
        rti
n       fdb     0
        end     start
