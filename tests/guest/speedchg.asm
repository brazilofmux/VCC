* CPU speed changes in the middle of a line. Each case starts from SYNC at the
* right edge of the picture, writes $FFD8 or $FFD9, and runs into a sled of
* NOPs (2 cycles each) until the FIRQ from the next right edge. The PC it
* stacks says how many NOPs fitted. Prints them for:
*   A: slow all along          B: slow, then fast
*   C: fast all along          D: fast, then slow
*   E: slow, then fast and back to slow in the next instruction
* Each is run many times, from a loop, so that every tier gets to it: prints
* the least and the most. EXEC 12291 draws bands in the border instead, never
* returning: see tests/speedchg.sh.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal

        org     $3000
start   lbra    count
        lbra    bands

one     macro
        lda     #100
        sta     times
        ldd     #$FFFF
        std     ,u
        clra
        clrb
        std     2,u
\4      sta     $FFD8+\1
        lda     $FF93
        sync                    ; F is set, so this only waits
        lda     $FF93
        sync
        lda     $FF93
        sta     $FFD8+\2
        sta     $FFD8+\3
        andcc   #$BF
        lbsr    sled
        dec     times
        lbne    \4
        leau    4,u
        endm

count   pshs    cc
        orcc    #$50
        lda     $FF03           ; PIA 60 Hz interrupt off: left pending, it
        anda    #$FE            ; would end every SYNC at once
        sta     $FF03
        tst     $FF02
        lda     #$7E            ; JMP at the FIRQ jump vector
        sta     $FEF4
        ldd     #firq
        std     $FEF5
        lda     #$DC            ; BASIC's setting plus FIRQ enable
        sta     $FF90
        clr     $FF92
        lda     $FF93
        lda     #$10
        sta     $FF93
        ldu     #table
        one     0,0,0,runa
        one     0,1,1,runb
        one     1,1,1,runc
        one     1,0,0,rund
        one     0,1,0,rune
        sta     $FFD8
        clr     $FF93
        lda     $FF93
        lda     #$CC
        sta     $FF90
        lda     $FF03
        ora     #1
        sta     $FF03
        puls    cc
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
        cmpa    #'E
        bls     pline
        rts
next    ldx     ptr             ; OUTNUM uses every register
        ldd     ,x++
        stx     ptr
        jmp     OUTNUM
ptr     fdb     0
times   fcb     0

* note where the sled was left, and return to the caller of the sled
firq    lda     $FF93
        ldd     1,s             ; the PC, above CC
        subd    #sled
        cmpd    ,u
        bhs     fmin
        std     ,u
fmin    cmpd    2,u
        bls     fmax
        std     2,u
fmax    leas    3,s
        orcc    #$50
        rts

sled    fill    $12,200
        rts

* On every line: wait for hsync, then red, fast, blue, red, slow, blue.
bands   orcc    #$50
        lda     $FF03
        anda    #$FE
        sta     $FF03
        lda     $FF01
        anda    #$FC
        sta     $FF01
        ldd     #$0300          ; 32 columns, but as a CoCo 3 mode: $FF9A does
        std     $FF98           ; nothing in the others
        lda     #$4C
        sta     $FF90
        lda     #$24
        ldb     #$09
        ldx     #$FF00
bline   tst     ,x
bwait   tst     1,x
        bpl     bwait
        sta     $FF9A
        sta     $FFD9
        stb     $FF9A
        sta     $FF9A
        sta     $FFD8
        stb     $FF9A
        bra     bline

table   rmb     40
        end     start
