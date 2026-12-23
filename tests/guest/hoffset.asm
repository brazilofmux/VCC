* When the GIME takes $FF9F, and what a line of code costs. Each line waits for
* the horizontal border, writes 4 (8 characters) to $FF9F, and 0 again after the
* picture has started. The write comes a CPU cycle later in each row of text,
* so the rows are shifted down to the one whose write is too late.
* The jump through $2F82 is extended indirect: at 8 cycles more instead of 5
* the loop no longer fits a line, and slips. $3100 is $04 for 40 columns, $00
* for 32, where every write is 8 cycles later. After Daniel Spears' GSCR6 and
* GSCR6D (github.com/coco-workshop/gime-data).
CNT     equ     $2F80           line of the text screen, 256 = 0 is its first
VEC     equ     $2F82           this row's code

        org     $3100
mode    fcb     $04

        org     $3200
start   orcc    #$50
        lds     #$2F00
        lda     #$6C            native video, MMU, GIME IRQ (for SYNC only)
        sta     $FF90
        clra
        sta     $FF91
        sta     $FF93
        lda     #$34            no PIA interrupts
        sta     $FF01
        sta     $FF03
        lda     $FF00
        lda     $FF02
        ldx     #$4000          the letters A to Z, over and over
        lda     #'A
fill    sta     ,x+
        inca
        cmpa    #'Z+1
        bne     fill2
        lda     #'A
fill2   cmpx    #$4400
        bne     fill
        lda     #$03            text, 8 lines a row
        sta     $FF98
        clra
        sta     $FF9A
        sta     $FF9C
        sta     $FF9E
        sta     $FF9F
        sta     $FFB0
        lda     #$E8            screen at $74000, $4000 to the CPU
        sta     $FF9D
        lda     #$3F
        sta     $FFB1
        ldx     #tab40
        lda     mode
        sta     $FF99
        bne     wide
        ldx     #tab32
wide    stx     row+1
        ldx     ,x
        stx     VEC
        sta     $FFD9           1.79 MHz
        lda     #186            256 - 70: lines of vertical border before the picture
        sta     CNT
        lda     #$18            horizontal and vertical border
        sta     $FF92
        lda     $FF92
loop    sync
        jmp     [VEC]
after   lda     $FF92
        bita    #$08
        beq     line
        lda     #186
        sta     CNT
        bra     look
line    inc     CNT
look    lda     CNT
        lsra
        lsra
        lsra
        lsla
row     ldx     #tab40
        ldx     a,x
        stx     VEC
        clr     $FF9F
        jmp     loop
* Wait 2 to 33 cycles, then write.
d2
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d3
        brn     *
        lda     #$04
        sta     $FF9F
        jmp     after
d4
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d5
        brn     *
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d6
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d7
        brn     *
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d8
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d9
        brn     *
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d10
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d11
        brn     *
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d12
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d13
        brn     *
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d14
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d15
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d16
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d17
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d18
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d19
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d20
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d21
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d22
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d23
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d24
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d25
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d26
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d27
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d28
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d29
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d30
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d31
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d32
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
d33
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        lda     #$04
        sta     $FF9F
        jmp     after
tab40
        fdb     d2,d3,d4,d5,d6,d7,d8,d9
        fdb     d10,d11,d12,d13,d14,d15,d16,d17
        fdb     d18,d19,d20,d21,d22,d23,d24,d25
        fdb     d25,d25,d25,d25,d25,d25,d25,d25
tab32
        fdb     d10,d11,d12,d13,d14,d15,d16,d17
        fdb     d18,d19,d20,d21,d22,d23,d24,d25
        fdb     d26,d27,d28,d29,d30,d31,d32,d33
        fdb     d33,d33,d33,d33,d33,d33,d33,d33
        end     start
