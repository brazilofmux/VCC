* SYNC and CWAI with an interrupt already pending. Both wait for a line
* to be asserted, not for it to change, so neither may sleep here. The
* line is the GIME's and nothing acknowledges it, so no new edge will
* come: a CPU that waits for one stops for good and prints nothing.
*   S1  SYNC, masked FIRQ pending: carries on
*   C1  CWAI, FIRQ pending: one interrupt taken
*   P1  and that within one scanline
OUTCH   equ     $A002           ; [vector] print char in A
FIRQV   equ     $010F           ; BASIC's RAM jump vector

        org     $3000
start   pshs    cc
        orcc    #$50
        ldx     FIRQV
        stx     save
        lda     FIRQV+2
        sta     save+2
        lda     #$7E
        sta     FIRQV
        ldx     #handler
        stx     FIRQV+1
        lda     $FF03           ; PIA 60 Hz interrupt off: GIME only
        sta     save03
        anda    #$FE
        sta     $FF03
        lda     $FF02
        lda     $FF01           ; hsync flag on the falling edge, no IRQs
        sta     save01
        anda    #$FC
        sta     $FF01
        clr     $FF91           ; timer counts scanlines
        lda     #$DC            ; BASIC's INIT0 plus GIME FIRQ
        sta     $FF90
        sta     $FFD9           ; fast: the last check must fit in a line
        clr     count
        clr     prompt
        clr     $FF92
        clr     $FF93
        tst     $FF93
        lda     #$20            ; timer FIRQ, 100 lines from now
        sta     $FF93
        lda     #100
        sta     $FF95
        clr     $FF94
        ldx     #0              ; wait well past it, masked
wait    leax    -1,x
        bne     wait
        sync
        inc     synced
        ldx     #$FF00
        tst     ,x              ; start of a line
edge    tst     1,x
        bpl     edge
        tst     ,x
        cwai    #$BF
        orcc    #$50
        clr     $FF93
        tst     $FF93
        sta     $FFD8
        lda     #$CC
        sta     $FF90
        lda     save01
        sta     $FF01
        lda     save03
        sta     $FF03
        ldx     save
        stx     FIRQV
        lda     save+2
        sta     FIRQV+2
        puls    cc
        lda     #'S
        ldb     synced
        bsr     row
        lda     #'C
        ldb     count
        bsr     row
        lda     #'P
        ldb     prompt
row     jsr     [OUTCH]
        tfr     b,a
        adda    #'0
        jsr     [OUTCH]
        lda     #13
        jmp     [OUTCH]

handler tst     1,x             ; has another line started?
        bmi     late
        inc     prompt
late    inc     count
        clr     $FF93
        tst     $FF93
        rti

save    rmb     3
save03  rmb     1
save01  rmb     1
count   fcb     0
prompt  fcb     0
synced  fcb     0
        end     start
