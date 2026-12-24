* Changes the picture height ($FF99) and the frame rate ($FF98) at random
* moments, and folds the vertical and timer interrupt flags seen on the way
* into a checksum. VCC runs lines that are not drawn many at a time, planned by
* the setting they begin with: the checksum shows whether a change was noted
* on the line it was made. Prints E and the checksum.
OUTCH   equ     $A002
OUTNUM  equ     $BDCC
        org     $3000
start   pshs    cc
        orcc    #$50
        lda     #$4C            CoCo 3 mode, no interrupts to the CPU
        sta     $FF90
        lda     #$28            but flags for vertical border and timer
        sta     $FF92
        ldx     #0
        ldy     #12000
loop    ldd     seed            16 bit shift register
        lsra
        rorb
        bcc     noxor
        eora    #$B4
noxor   std     seed
        andb    #$60
        orb     #$15            random height, 80 columns
        stb     $FF99
        lda     seed
        anda    #$07
        bne     same            one change in eight is of the frame rate
        lda     seed+1
        anda    #$08
        ora     #$03
        sta     $FF98
same    ldb     seed+1          wait 0 to 255 loops, up to 11 lines
wait    lda     $FF92           reading clears the flags
        anda    #$08
        beq     none
        leax    1,x             count them, and where in the wait they came
        abx
        exg     d,x
        rola
        rolb
        adca    #0
        exg     d,x
none    decb
        cmpb    #$FF
        bne     wait
        leay    -1,y
        bne     loop
        lda     #$CC
        sta     $FF90
        clr     $FF92
        lda     #$03
        sta     $FF98
        lda     #$15
        sta     $FF99
        lda     $FF92
        puls    cc
        pshs    x
        lda     #'E
        jsr     [OUTCH]
        puls    d
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        rts
seed    fdb     $ACE1
        end     start
