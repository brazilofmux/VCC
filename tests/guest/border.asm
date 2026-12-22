* GIME border interrupts and horizontal offset. Enabling the vertical or
* horizontal interrupt while the raster is in that border latches it at
* once. At start each pass enables it and looks. Prints
*   V passes in the picture, passes in the vertical border (29 cycles each)
*   H passes out of 4000 that latched the horizontal interrupt
* Entered at start+3, start+6 or start+9 it fills the screen and writes the
* horizontal offset twice a line for ever: in the left border, then in the
* picture. The values are 2 and 10, 2 and 2, or 10 and 10.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
HRWIDTH equ     $E7             ; BASIC: 0 for 32 columns

        org     $3000
start   lbra    probe
        lbra    both
        lbra    two
        lbra    ten

probe   orcc    #$50
        clr     $FF93
pic1    lbsr    vert            ; find the end of a border
        bne     pic1
pic2    lbsr    vert            ; now start on a whole picture
        beq     pic2
pic3    lbsr    vert
        bne     pic3
        ldx     #0
vpic    clr     $FF92           ; 29 cycles a pass
        ldb     #$08
        stb     $FF92
        ldb     $FF92
        leax    1,x
        bitb    #$08
        beq     vpic
        ldy     #0
vbor    clr     $FF92
        ldb     #$08
        stb     $FF92
        ldb     $FF92
        leay    1,y
        bitb    #$08
        bne     vbor
        stx     npic
        sty     nbor
        ldx     #0
        ldy     #4000
hloop   clr     $FF92           ; 40 cycles a pass, hit or miss
        ldb     #$10
        stb     $FF92
        ldb     $FF92
        bitb    #$10
        beq     hmiss
        leax    1,x
        bra     hnext
hmiss   leau    1,x
        bra     hnext
hnext   leay    -1,y
        bne     hloop
        stx     nhor
        clr     $FF92
        tst     $FF92
        lda     #'V
        jsr     [OUTCH]
        ldd     npic
        jsr     OUTNUM
        lda     #32
        jsr     [OUTCH]
        ldd     nbor
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        lda     #'H
        jsr     [OUTCH]
        ldd     nhor
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        rts

vert    clr     $FF92
        ldb     #$08
        stb     $FF92
        ldb     $FF92
        bitb    #$08
        rts

both    ldd     #$020A
        bra     offset
two     ldd     #$0202
        bra     offset
ten     ldd     #$0A0A
offset  std     value
        ldx     #1200           ; push what was typed off the screen
        lda     #'0
fill    pshs    a,x
        jsr     [OUTCH]
        puls    a,x
        inca
        cmpa    #'Z
        bls     fill1
        lda     #'0
fill1   leax    -1,x
        bne     fill
        orcc    #$50
        lda     $FF03           ; PIA 60 Hz interrupt off: left pending, it
        anda    #$FE            ; would end every SYNC at once
        sta     $FF03
        tst     $FF02
        lda     #$5C            ; BASIC's INIT0 plus GIME FIRQ
        sta     $FF90
        clr     $FF92
        lda     #$10
        sta     $FF93
        ldd     value
line    tst     $FF93           ; acknowledge
        sync                    ; right edge: FIRQ is masked, so carry on
        bsr     write           ; ends the emulator's block at the line's end
        bra     line
write   sta     $FF9F           ; clock 128 of the next line: left border
        exg     a,a
        exg     a,a
        stb     $FF9F           ; clock 464: the picture starts at 185
        rts

value   rmb     2
npic    rmb     2
nbor    rmb     2
nhor    rmb     2
        end     start
