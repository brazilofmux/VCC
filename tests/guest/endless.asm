* A text picture that never ends: with interrupts off, ask for a screen height
* of "none" while the picture is being drawn. The row address then runs on,
* round and round video memory. $3100 holds the $FF99 value to use.
        org     $3100
mode    fcb     $40             $40, $45, $55: 32, 40, 80 columns

        org     $3000
start   orcc    #$50
        lda     #$4C            native video, MMU, vector RAM, standard SCS
        sta     $FF90
        lda     #$03            text, 8 lines a row
        sta     $FF98
        lda     mode
        anda    #$1F            the same width, 192 lines
        sta     $FF99
        lda     $FF03           field sync sets the flag, no interrupt
        anda    #$FC
        sta     $FF03
        lda     $FF02
wait    lda     $FF03
        bpl     wait
        lda     $FF02
wait2   lda     $FF03           a whole frame at the new width
        bpl     wait2
        lda     $FF02
        ldx     #1500           about 105 lines at 0.89 MHz: inside the picture
delay   leax    -1,x
        bne     delay
        lda     mode
        sta     $FF99
        bra     *
        end     start
