* In which CPU cycle the GIME's interrupts are seen, by the width of the
* picture's dots. For a real CoCo 3, 6809 or 6309, from the 32 column screen:
*       LOADM"EDGES":EXEC
* SYNC ends on the horizontal border in a mode with dots of 2. Then the mode
* changes, and NOPs run until the next interrupt: the next border (BORDER) or,
* through the PIA, the next horizontal sync (HSYNC). Each is done with an odd
* and an even number of cycles before the NOPs, and the sum of the two counts
* is the time in single cycles. A * says that the 200 tries did not all agree.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal

        org     $3000
start   pshs    cc
        orcc    #$50
        lda     $FF01
        ldb     $FF03
        std     pias
        anda    #$FC            ; PIA interrupts off, hsync's falling edge
        sta     $FF01
        andb    #$FE
        stb     $FF03
        lda     $FF00
        lda     $FF02
        ldx     $FEF4
        stx     vecs
        ldx     $FEF6
        stx     vecs+2
        ldx     $FEF8
        stx     vecs+4
        lda     #$7E            ; JMP
        sta     $FEF4
        sta     $FEF7
        ldx     #firq
        stx     $FEF5
        ldx     #irq
        stx     $FEF8
        lda     #$5C            ; CoCo 3 mode, GIME FIRQ
        sta     $FF90
        lda     #$80            ; graphics
        sta     $FF98
        clr     $FF92
        ldu     #table
        clr     row
rows    lda     row
        sta     $FFD8
        bita    #2              ; rows 2 and 3 are fast
        beq     slow
        sta     $FFD9
slow    clr     col
cols    ldx     #modes
        ldb     col
        abx
        lda     ,x
        sta     mode
        ldd     #0
        std     ,u              ; sum of the least
        std     2,u             ; sum of the most
        lda     #$86            ; LDA #: 2 cycles
        bsr     try
        lda     #$21            ; BRN: 3
        bsr     try
        leau    4,u
        inc     col
        lda     col
        cmpa    #4
        blo     cols
        inc     row
        lda     row
        cmpa    #4
        blo     rows

        sta     $FFD8           ; put BASIC's things back
        clr     $FF93
        lda     $FF93
        clr     $FF98
        clr     $FF99
        lda     #$CC
        sta     $FF90
        ldx     vecs
        stx     $FEF4
        ldx     vecs+2
        stx     $FEF6
        ldx     vecs+4
        stx     $FEF8
        lda     $FF00
        lda     $FF02
        ldd     pias
        sta     $FF01
        stb     $FF03
        puls    cc
        lbra    show

* 200 tries with A as the instruction that makes the odd cycle
try     sta     odd
        lda     pias
        anda    #$FC
        ldb     row
        andb    #1
        beq     pia
        inca                    ; hsync's falling edge
pia     sta     piaon
        lda     #200
        sta     times
        ldd     #$FFFF
        std     least
        clra
        clrb
        std     most
again   lda     $FF01           ; the PIA's would end SYNC too
        anda    #$FC
        sta     $FF01
        lda     #$08            ; dots of 2
        sta     $FF99
        lda     #$10            ; the horizontal border's
        sta     $FF93
        lda     $FF93
        sync
        lda     $FF93
        sync
        lda     $FF93
        ldb     row             ; BORDER keeps it on, HSYNC does not
        andb    #1
        ldx     #enables
        abx
        lda     ,x
        ldb     mode
        ldx     #$FF93
        sync
        stb     $FF99
        sta     ,x
        lda     ,x              ; clears it
        lda     $FF00           ; clears the sync of this line
        lda     piaon
        sta     $FF01
odd     brn     *+2
        andcc   #$AF
        lbsr    sled
        dec     times
        bne     again
        ldd     least
        addd    ,u
        std     ,u
        ldd     most
        addd    2,u
        std     2,u
        rts

* note how far the NOPs came, and return to the caller of the sled
irq     lda     $FF00
        ldd     10,s
        leas    12,s
        bra     note
firq    lda     $FF93
        ldd     1,s
        leas    3,s
note    orcc    #$50
        subd    #sled
        cmpd    least
        bhs     n1
        std     least
n1      cmpd    most
        bls     n2
        std     most
n2      rts

show    ldx     #title
        bsr     print
        ldu     #table
        clr     row
s1      lda     row
        ldb     #13
        mul
        ldx     #names
        abx
        bsr     print
        lda     #4
        sta     col
s2      lda     #32
        jsr     [OUTCH]
        ldd     ,u
        cmpd    #10
        bhs     s3
        lda     #32
        jsr     [OUTCH]
s3      ldd     ,u
        pshs    u
        jsr     OUTNUM          ; uses every register
        puls    u
        ldd     ,u
        cmpd    2,u
        beq     s4
        lda     #'*
        jsr     [OUTCH]
s4      leau    4,u
        dec     col
        bne     s2
        lda     #13
        jsr     [OUTCH]
        inc     row
        lda     row
        cmpa    #4
        blo     s1
        rts
print   lda     ,x+
        beq     p1
        jsr     [OUTCH]
        bra     print
p1      rts

title   fcb     13
        fcc     "DOT WIDTH     1  2  4  8"
        fcb     13,0
names   fcc     "SLOW BORDER "
        fcb     0
        fcc     "SLOW HSYNC  "
        fcb     0
        fcc     "FAST BORDER "
        fcb     0
        fcc     "FAST HSYNC  "
        fcb     0
modes   fcb     $10,$08,$00,$01 ; $FF99 for dots of 1, 2, 4 and 8
enables fcb     $10,$00
pias    fdb     0
vecs    rmb     6
row     fcb     0
col     fcb     0
mode    fcb     0
piaon   fcb     0
times   fcb     0
least   fdb     0
most    fdb     0
table   rmb     64
sled    fill    $12,200
        rts
        end     start
