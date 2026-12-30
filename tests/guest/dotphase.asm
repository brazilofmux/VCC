* When SYNC wakes on the horizontal border interrupt, in graphics modes with
* dots of 1, 2, 4 and 8. A fixed time after it a red band is drawn in the
* border. The mode ($FF99) is at start+3, and at start+4 not 0 is for 1.79 MHz.
        org     $3000
start   lbra    begin
vres    fcb     $08
fast    fcb     1
begin   orcc    #$50
        lda     $FF01           ; PIA interrupts off: they would end SYNC too
        anda    #$FE
        sta     $FF01
        lda     $FF03
        anda    #$FE
        sta     $FF03
        lda     $FF00
        lda     $FF02
        lda     #$5C            ; CoCo 3 mode, GIME FIRQ
        sta     $FF90
        lda     #$80            ; graphics
        ldb     vres,pcr
        std     $FF98
        clra
        sta     $FF9A
        sta     $FFD8
        tst     fast,pcr
        beq     arm
        sta     $FFD9
        lda     #9              ; or the band is left of the screen
        sta     loops,pcr
arm     clr     $FF92
        lda     #$10            ; the horizontal border's
        sta     $FF93
line    ldb     $FF93           ; clears it
        lda     #$24            ; red
        ldb     loops,pcr
        sync
delay   decb                    ; 5 cycles
        bne     delay
        sta     $FF9A
        stb     $FF9A           ; black
        bra     line
loops   fcb     4
        end     start
