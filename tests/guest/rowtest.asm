* How the GIME steps through rows when the row height, the mode or the
* scroll register changes part way down the picture.
*
* LOADM"ROWTEST", EXEC, then keys 1 to 4:
*   1  row heights: 9, 10, 11 and 2 lines ($FF98 codes 4, 5, 6, 2), changed
*      at the start of a row
*   2  row height changed in the middle of a row
*   3  text to 1 line graphics and back, in the middle of a row
*   4  scroll register ($FF9C) changed part way down: 0, 4, 0, 12
*
* Every row of video memory holds its own row number, so the number in a
* band says how many rows were stepped through above it. Bands take turns
* white and colored; the white ones are always 40 column text, 8 lines to a
* row. Reset to leave.
        org     $3000
start   clrb
go      orcc    #$50
        lds     #$3000
        stb     which,pcr
        lda     #$FF
        tfr     a,dp
        lda     #$34
        sta     <$01            ; PIA interrupts off
        sta     <$03
        sta     <$21
        sta     <$23
        lda     #$4C
        sta     <$90            ; CoCo 3 mode, MMU, no GIME interrupts
        sta     <$DF            ; all RAM

* Fill rows 0 to 223, each 32 times its number: "nnn " with attributes.
        clr     row,pcr
        lda     #$30
fpage   sta     <$A3
        pshs    a
        ldx     #$6000
frow    ldb     row,pcr
        lda     #'0
hund    cmpb    #100
        blo     hdone
        subb    #100
        inca
        bra     hund
hdone   sta     digits,pcr
        lda     #'0
tens    cmpb    #10
        blo     tdone
        subb    #10
        inca
        bra     tens
tdone   sta     digits+1,pcr
        addb    #'0
        stb     digits+2,pcr
        ldy     #32
fcell   clrb                    ; foreground 0, background 0
        lda     digits,pcr
        std     ,x++
        lda     digits+1,pcr
        std     ,x++
        lda     digits+2,pcr
        std     ,x++
        lda     #$20
        std     ,x++
        leay    -1,y
        bne     fcell
        inc     row,pcr
        cmpx    #$8000
        blo     frow
        puls    a
        inca
        cmpa    #$37
        blo     fpage

        ldx     #$FFB0          ; a plain palette
        leay    colors,pcr
        ldb     #16
pal     lda     ,y+
        sta     ,x+
        decb
        bne     pal
        ldd     #$C000
        std     <$9D
        lda     #$80            ; 256 byte rows, always
        sta     <$9F
        sta     <$D9            ; double speed

* One frame.
frame   ldb     which,pcr
        aslb
        leay    screens,pcr
        ldd     b,y
        leay    d,y
        lda     #$35            ; wait for field sync
        sta     <$03
        lda     <$02
        sync
        lda     #$34
        sta     <$03
        lda     <$02
        lda     #$35            ; count hsyncs
        sta     <$01
        lda     <$00
        ldx     ,y++            ; the first band starts with the picture
        leax    TOTOP,x
        ldd     ,y++
        std     <$98
        ldd     ,y++
        sta     <$9C
        stb     <$B0
        stb     <$9A

* Wait X lines, then to the middle of the picture, and start the next band.
band    sync
        lda     <$00
        leax    -1,x
        bne     band
        ldb     #7
mid     decb
        bne     mid
        ldx     ,y++
        ldd     ,y++
        std     <$98
        ldd     ,y++
        sta     <$9C
        stb     <$B0
        stb     <$9A
        cmpx    #0
        bne     band

        lda     #$34
        sta     <$01
        ldb     #3              ; a digit pressed?
keys    leau    cols,pcr
        lda     b,u
        sta     <$02
        nop
        nop
        lda     <$00
        bita    #$10
        bne     nokey
        stb     which,pcr
nokey   decb
        bpl     keys
        lda     #$FF
        sta     <$02
        lbra    frame


TOTOP   equ     41              ; hsyncs from field sync to the picture
which   fcb     0
row     fcb     0
digits  rmb     3
cols    fcb     $FD,$FB,$F7,$EF ; keyboard columns of 1 to 4
colors  fcb     63,63,38,54,45,36,27,18,0,0,0,0,0,0,0,0

* Lines in the band (0: the rest), $FF98, $FF99, $FF9C, color. A band's
* settings are written in the middle of its first line.
screens fdb     scr1-screens,scr2-screens,scr3-screens,scr4-screens
scr1    fdb     16
        fcb     $03,$25,0,63
        fdb     27
        fcb     $04,$25,0,45
        fdb     16
        fcb     $03,$25,0,63
        fdb     30
        fcb     $05,$25,0,45
        fdb     16
        fcb     $03,$25,0,63
        fdb     33
        fcb     $06,$25,0,45
        fdb     16
        fcb     $03,$25,0,63
        fdb     20
        fcb     $02,$25,0,45
        fdb     0
        fcb     $03,$25,0,63
scr2    fdb     21
        fcb     $03,$25,0,63
        fdb     24
        fcb     $02,$25,0,45
        fdb     44
        fcb     $03,$25,0,63
        fdb     20
        fcb     $06,$25,0,45
        fdb     40
        fcb     $03,$25,0,63
        fdb     20
        fcb     $07,$25,0,45
        fdb     0
        fcb     $03,$25,0,63
scr3    fdb     21
        fcb     $03,$25,0,63
        fdb     24
        fcb     $81,$3E,0,45
        fdb     0
        fcb     $03,$25,0,63
scr4    fdb     40
        fcb     $03,$25,0,63
        fdb     40
        fcb     $03,$25,4,45
        fdb     40
        fcb     $03,$25,0,63
        fdb     0
        fcb     $03,$25,12,45
        end     start
