* GIME mode changes part way down the picture. Graphics, then text, then
* graphics again. Every 256 bytes of video memory is one row, and holds its
* own row number as text, so the text part of the picture says which row
* the GIME had come to. Color 0 and the border change right after each mode
* write: that marks where on the screen the CPU made it. It goes from blue
* to white to green, with black text on the white.
*
*   1  normal speed, 200 lines throughout
*   2  normal speed, 192 lines in the text part
*   3  double speed, 200 lines throughout
*   4  double speed, 192 lines in the text part
*   5  as 1, but with 32 columns of text: does that have attributes?
*
* Press 1 to 5. Entered at start+3*n it begins with screen n+1.
        setdp   $FF

KEYCOL  equ     $FF02
TOTEXT  equ     182             ; lines from field sync to each change
TOGRAF  equ     54              ; and from the first to the second

        org     $3000
start   lbra    one
        lbra    two
        lbra    three
        lbra    four
one     ldb     #0
        bra     go
two     ldb     #1
        bra     go
three   ldb     #2
        bra     go
four    ldb     #3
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
        clr     <$9C
        lda     #$80            ; 256 byte rows, always
        sta     <$9F

* One frame.
frame   ldb     which,pcr
        lslb
        lslb
        leay    tests,pcr
        leay    b,y
        tst     1,y             ; speed
        beq     slow
        sta     <$D9
        bra     sync
slow    sta     <$D8
sync    lda     #$35            ; wait for field sync
        sta     <$03
        lda     <$02
        sync
        lda     #$34
        sta     <$03
        lda     <$02
        ldd     #$813E          ; graphics, 320 wide, 200 lines
        std     <$98
        ldd     #$0909          ; blue
        sta     <$9A
        stb     <$B0
        lda     #$35            ; count hsyncs
        sta     <$01
        lda     <$00
        ldx     #TOTEXT
        lda     #$03            ; 40 columns, 8 lines to a row
        ldb     ,y
        tfr     d,u
        bsr     lines
        stu     <$98
        lda     #63             ; white
        sta     <$B0
        sta     <$9A
        ldx     #TOGRAF
        ldu     #$813E
        bsr     lines
        stu     <$98
        lda     #$12            ; green
        sta     <$B0
        sta     <$9A
        lda     #$34
        sta     <$01

        ldb     #4              ; a digit pressed?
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

* Wait X lines, then to the middle of the picture at either speed.
lines   ldb     2,y
lloop   sync
        lda     <$00
        leax    -1,x
        bne     lloop
mid     decb
        bne     mid
        rts

which   fcb     0
row     fcb     0
digits  rmb     3
cols    fcb     $FD,$FB,$F7,$EF,$DF     ; keyboard columns of 1 to 5
tests   fcb     $25,0,1,0       ; the text part's $FF99, double speed, delay
        fcb     $05,0,1,0
        fcb     $25,1,7,0
        fcb     $05,1,7,0
        fcb     $21,0,1,0
colors  fcb     9,63,38,54,45,36,27,18,0,0,0,0,0,0,0,0
        end     start
