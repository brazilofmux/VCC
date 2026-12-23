* Two colours with 128 or 160 bytes a row: $3100 holds the $FF99 value, $78
* or $7C. Video memory holds $80,$FF,$7F,$FF over and over. A GIME has no dot
* rate for these modes and uses its slowest, so it shows bit 7 of every second
* byte, 8 pixels wide: lit, dark, lit, dark.
        org     $3100
mode    fcb     $7C

        org     $3000
start   orcc    #$50
        ldx     #$FFA0          $60000 up at $8000
        lda     #$30
        sta     $FFA4
        inca
        sta     $FFA5
        inca
        sta     $FFA6
        lda     #$4C            native video, MMU, vector RAM, standard SCS
        sta     $FF90
        ldx     #$8000
        ldd     #$80FF
        ldu     #$7FFF
fill    std     ,x++
        stu     ,x++
        cmpx    #$E000
        blo     fill
        lda     #$87            graphics, one row down the whole screen
        sta     $FF98
        lda     mode
        sta     $FF99
        lda     #$24            border red
        sta     $FF9A
        clr     $FF9C
        lda     #$C0            screen at $60000
        sta     $FF9D
        clr     $FF9E
        clr     $FF9F
        clr     $FFB0           dark black, lit white
        lda     #$3F
        sta     $FFB1
        bra     *
        end     start
