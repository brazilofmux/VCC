* GIME timer starts, counted in scanlines (value 6, $FF91 bit 5 = 0). Each
* write is made early in a line; the lines to the timer flag are counted with
* the horizontal border flag, which comes once at the end of every line.
* Prints the first two intervals after:
*   A: stopped, $FF95 then $FF94
*   B: stopped, STD $FF94
*   C: stopped, $FF95 alone
*   D: stopped, $FF95, $FF94 in the next line (counted from there)
*   E: running, $FF95 then $FF94
*   F: running, just expired, $FF95 then $FF94
*   G: running, just expired, $FF95 alone
*   H: running, $FF95 alone in mid count
* and I: the IRQ flags after reading them, writing $FF90, reading them again,
* while the FIRQ side still holds its own timer flag, and that side's flags.
* J: the flag after $FF95 alone, and after STD $FF94, on the 279 ns clock.
* Then lines again (999 = never):
*   K: running, 0 written: the flag at once, then lines to the next
*   L: 0 written at 1.79 MHz, in mid line: to the last flag, and to another
*   M: value 4000, half counted by lines, then switched to the 279 ns clock
*   N: value 4000, all but about 100 counted at 279 ns, then switched to lines:
*      1 if the flag comes after 60 to 250 of them; then 0
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
N       equ     6

        org     $3000
start   pshs    cc
        orcc    #$50
        clr     $FF91
        ldu     #table
* --- A ---
        lbsr    stop
        lda     #N
        ldb     #0
        sta     $FF95
        stb     $FF94
        lbsr    two
* --- B ---
        lbsr    stop
        ldd     #N
        std     $FF94
        lbsr    two
* --- C ---
        lbsr    stop
        lda     #N
        sta     $FF95
        lbsr    two
* --- D ---
        lbsr    stop
        lda     #N
        sta     $FF95
        lbsr    line
        clr     $FF94
        lbsr    two
* --- E ---
        lbsr    stop
        ldd     #$0140
        stb     $FF95
        sta     $FF94
        lbsr    line
        lbsr    line
        lbsr    line
        ldd     #N
        stb     $FF95
        sta     $FF94
        lbsr    two
* --- F ---
        lbsr    fired
        ldd     #N
        stb     $FF95
        sta     $FF94
        lbsr    two
* --- G ---
        lbsr    fired
        lda     #N
        sta     $FF95
        lbsr    two
* --- H ---
        lbsr    stop
        lda     #12
        clrb
        sta     $FF95
        stb     $FF94
        lbsr    line
        lbsr    line
        lbsr    line
        lda     #N
        sta     $FF95
        lbsr    two
* --- I ---
        lbsr    stop
        lda     #$20
        sta     $FF92
        sta     $FF93
        lda     $FF93
        lda     #N
        sta     $FF95
        clr     $FF94
        ldx     #400
iwait   leax    -1,x
        bne     iwait
        clr     $FF95           ; stop it, so that no new flag comes
        clr     $FF94
        ldx     #400
iwait2  leax    -1,x
        bne     iwait2
        lda     $FF92
        lda     #$CC            ; as BASIC's 32 column screen, interrupts off
        sta     $FF90
        ldb     $FF92
        andb    #$20
        clra
        std     ,u++
        ldb     $FF93
        andb    #$20
        clra
        std     ,u++
        clr     $FF93
* --- J ---
        lbsr    stop
        lda     #$20
        sta     $FF91
        lda     #$FF
        sta     $FF95
        lbsr    fast
        lbsr    stop
        ldd     #$00FF
        std     $FF94
        lbsr    fast
        lbsr    stop
        clr     $FF91
* --- K ---
        lbsr    stop
        lda     #100
        lbsr    run
        lbsr    line
        lbsr    line
        clr     $FF95
        clr     $FF94
        ldb     $FF92
        andb    #$20
        clra
        std     ,u++
        lbsr    count
* --- L ---
        lbsr    stop
        lda     #100
        lbsr    run
        lbsr    line
        sta     $FFD9
        lbsr    line            ; a while, for the new speed to settle
        lbsr    line
        lbsr    line
        lda     #5              ; on past hsync, to mid line
lmid    deca
        bne     lmid
        clr     $FF95
        clr     $FF94
        lbsr    two
        sta     $FFD8
* --- M ---
        lbsr    stop
        ldd     #4000
        stb     $FF95
        sta     $FF94
        ldy     #2000
mwait   lbsr    line
        leay    -1,y
        bne     mwait
        lda     #$20
        sta     $FF91
        lbsr    two
* --- N ---
        lbsr    stop
        lbsr    line
        ldd     #4000
        stb     $FF95
        sta     $FF94
        ldy     #17
nwait   lbsr    line
        leay    -1,y
        bne     nwait
        clr     $FF91
        lbsr    count
        ldd     ,--u
        ldx     #0
        cmpd    #60
        blo     nout
        cmpd    #250
        bhi     nout
        leax    1,x
nout    stx     ,u++
        ldx     #0
        stx     ,u++
        lbsr    stop
        clr     $FF95
        clr     $FF94
        clr     $FF92
        puls    cc
* --- print ---
        ldd     #table
        std     ptr
        lda     #'A
pline   pshs    a
        jsr     [OUTCH]
        bsr     next
        lda     #'/
        jsr     [OUTCH]
        bsr     next
        lda     #13
        jsr     [OUTCH]
        puls    a
        inca
        cmpa    #'N
        bls     pline
        rts
next    ldx     ptr             ; OUTNUM uses every register
        ldd     ,x++
        stx     ptr
        jmp     OUTNUM
ptr     fdb     0

* start the timer with A
run     clrb
        sta     $FF95
        stb     $FF94
        rts

* wait, and store whether the timer flag came
fast    ldx     #400
jwait   leax    -1,x
        bne     jwait
        ldb     $FF92
        andb    #$20
        clra
        std     ,u++
        rts

* stop the timer, then return early in a line with no flags set
stop    lda     #$30
        sta     $FF92           ; timer and horizontal border
        clr     $FF95
        clr     $FF94
        ldx     #400
swait   leax    -1,x
        bne     swait
        lda     $FF92
* return early in the next line
line    lda     $FF92
        bita    #$10
        beq     line
        lda     #1
lwait   deca
        bne     lwait
        lda     $FF92
        rts

* run with value 3 and return just after the timer expires
fired   lbsr    stop
        lda     #3
        clrb
        sta     $FF95
        stb     $FF94
fwait   lda     $FF92
        bita    #$20
        beq     fwait
        rts

* store the lines to each of the next two timer flags at U
two     bsr     count
count   ldx     #0
cloop   lda     $FF92
        bita    #$10
        beq     cnoh
        leax    1,x
        cmpx    #999
        beq     cdone
cnoh    bita    #$20
        beq     cloop
cdone   stx     ,u++
        rts

table   rmb     60
        end     start
