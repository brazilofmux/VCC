* How soon SYNC wakes: from one field sync at 1.79 MHz, a fixed delay, then
* turns of a 13 cycle loop to the next one. The count is GIMETST1's, by Luc
* Dion, at both of its places in the delay loop. 1982 on a real CoCo 3.
PRINT   equ     $BDCC           D in decimal

        org     $3000
start   pshs    cc,dp
        orcc    #$50
        clra
        tfr     a,dp
        lda     $FF01           field sync only
        pshs    a
        anda    #$FE
        sta     $FF01
        lda     $FF03
        pshs    a
        ora     #$01
        sta     $FF03
        sta     $FFD9
        lda     $FF02
        sync
        lda     $FF02
        ldb     #200
delay   tsta
        tsta
        tsta
        tsta
        tsta
        tsta
        tsta
        tsta
        decb
        bne     delay
        bsr     count
        sta     $FFD8
        puls    a
        sta     $FF03
        puls    a
        sta     $FF01
        lda     $FF02
        puls    cc,dp
        tfr     x,d
        jmp     PRINT

count   ldx     #0
turn    leax    1,x
        lda     $FF03
        bpl     turn
        lda     $FF02
        rts
        end     start
