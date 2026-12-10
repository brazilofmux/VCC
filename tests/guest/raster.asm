* Mid-line register writes. On every scanline, wait for hsync and then
* change the border color back to back: each extended STA is 5 cycles, so
* at 0.89 MHz the bands are 80 pixels wide (16 per cycle). One pass fits
* in a line (57 cycles). Never returns.
        org     $3000
start   orcc    #$50
        lda     $FF03           ; hsync flag on the falling edge, no IRQs
        anda    #$FE
        sta     $FF03
        lda     $FF01
        anda    #$FC
        sta     $FF01
        lda     #$24            ; red
        ldb     #$09            ; blue
        ldx     #$FF00
line    tst     ,x              ; clear the hsync flag
wait    tst     1,x
        bpl     wait
        sta     $FF9A
        stb     $FF9A
        sta     $FF9A
        stb     $FF9A
        sta     $FF9A
        stb     $FF9A
        bra     line
        end     start
