* Picture heights: a screen with marked lines, 256 bytes a row.
* White on lines 1 and 192, red on 199, yellow on 210, green on 225. Keys 1 to
* 4 write only $FF99, with height setting 0 to 3. Never returns. See
* tests/height.sh.
        org     $3000
start   orcc    #$50
        ldx     #pal
        ldy     #$FFB0
p1      lda     ,x+
        sta     ,y+
        cmpy    #$FFB6
        blo     p1
        clr     line
        lda     #$10
        sta     blk
b1      lda     blk
        sta     $FFA2
        ldx     #$4000
l1      lda     #$11
        ldb     line
        beq     white
        cmpb    #191
        beq     white
        cmpb    #198
        beq     red
        cmpb    #209
        beq     yel
        cmpb    #224
        beq     grn
        bra     fill
white   lda     #$22
        bra     fill
red     lda     #$33
        bra     fill
yel     lda     #$55
        bra     fill
grn     lda     #$44
fill    clrb
f1      sta     ,x+
        decb
        bne     f1
        lda     #$55
        sta     -256,x
        sta     -97,x
        inc     line
        cmpx    #$6000
        blo     l1
        inc     blk
        lda     blk
        cmpa    #$18
        blo     b1
        lda     #$3A
        sta     $FFA2
        lda     #$4C
        sta     $FF90
        lda     #$80
        sta     $FF98
        lda     #$1E
        sta     $FF99
        lda     #$38
        sta     $FF9A
        clr     $FF9B
        clr     $FF9C
        lda     #$40
        sta     $FF9D
        clr     $FF9E
        lda     #$80
        sta     $FF9F
key     jsr     [$A000]
        beq     key
        suba    #'1
        cmpa    #3
        bhi     key
        ldb     #32
        mul
        orb     #$1E
        stb     $FF99
        bra     key
pal     fcb     0,9,63,36,18,54
line    fcb     0
blk     fcb     0
        end     start
