* Changes the picture's height, the frame rate and, in some modes, the width
* and colours at random times, and makes a checksum of when the vertical border
* and timer flags are seen in $FF92 meanwhile. For comparing ways of running
* that must give the same, see tests/randmode.sh; which number is right it
* cannot say.
*   $2F00 the seed, $2F03 how many changes (two bytes each)
*   $2F02 1 = more values for $FF98 and $FF99, 2 = 1.79 MHz, 4 = IRQ on
OUTCH   equ     $A002
OUTNUM  equ     $BDCC
        org     $3000
start   pshs    cc
        orcc    #$50
        ldd     $2F00
        std     seed
        lda     $2F02
        bita    #2
        beq     slow
        sta     $FFD9
slow    ldd     $FEF7
        std     vec
        lda     $FEF9
        sta     vec+2
        lda     $FF03
        sta     pia
        lda     #$7E
        sta     $FEF7
        ldd     #irq
        std     $FEF8
        lda     $2F02
        anda    #4
        lsla
        lsla
        lsla
        ora     #$4C
        sta     $FF90
        clr     $FF92
        ldx     #0
        ldy     $2F03
        lda     $FF03           start on a field sync, to the cycle
        ora     #1
        sta     $FF03
        lda     $FF02
        sync
        lda     $FF02
        sync
        lda     $FF02
        clr     $FF91           the timer's phase too
        lda     #77
        sta     $FF95
        clr     $FF94
        lda     #$28            flags for vertical border and timer
        sta     $FF92
        lda     pia
        sta     $FF03
        lda     $FF92
        lda     $2F02
        bita    #4
        beq     loop
        lda     $FF03
        anda    #$FE
        sta     $FF03
        lda     $FF02
        andcc   #$EF
loop    ldd     seed            16 bit shift register
        lsra
        rorb
        bcc     noxor
        eora    #$B4
noxor   std     seed
        andb    #$60
        orb     #$15            random height, 80 columns
        lda     $2F02
        bita    #1
        beq     plain
        lda     seed
        anda    #$1F
        pshs    a
        andb    #$60
        orb     ,s+
plain
        stb     $FF99
        lda     seed
        anda    #$07
        bne     same            one change in eight is of the frame rate
        lda     seed+1
        anda    #$08
        ora     #$03
        pshs    a
        lda     $2F02
        bita    #1
        beq     pl2
        lda     seed
        lsra
        lsra
        lsra
        anda    #7
        ora     ,s
        anda    #$0F
        sta     ,s
pl2     puls    a
        sta     $FF98
        ldb     #0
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
        lbne    loop
        lda     #$CC
        sta     $FF90
        clr     $FF92
        lda     #$03
        sta     $FF98
        lda     #$15
        sta     $FF99
        lda     $FF92
        orcc    #$50
        sta     $FFD8
        ldd     vec
        std     $FEF7
        lda     vec+2
        sta     $FEF9
        lda     pia
        sta     $FF03
        lda     $FF02
        puls    cc
        pshs    x
        lda     #'E
        jsr     [OUTCH]
        puls    d
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        rts
irq     lda     $FF92
        ldd     4,s
        addd    irqc
        std     4,s
        ldd     irqc
        addd    #7
        std     irqc
        rti
irqc    fdb     1
vec     rmb     3
pia     rmb     1
seed    fdb     $ACE1
        end     start
