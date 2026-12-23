* GIME-X turbo ($5A to $FFD9), as speedchg.asm does for the other speeds: the
* least and the most NOPs that fit in the rest of a line for
*   A: slow, then turbo        B: turbo all along
*   C: turbo, then slow        D: turbo, then fast
*   E: fast, then turbo
* B holds $5A, A never does. See tests/turbo.sh.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal

        org     $3000
start   lbra    count

one     macro
        lda     #100
        sta     times
        ldd     #$FFFF
        std     ,u
        clra
        clrb
        std     2,u
\7      ldb     #$5A
        st\1     $FFD8+\2
        lda     $FF93
        sync
        lda     $FF93
        sync
        lda     $FF93
        st\3     $FFD8+\4
        st\5     $FFD8+\6
        andcc   #$BF
        lbsr    sled
        dec     times
        lbne    \7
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
        one     a,0,b,1,b,1,runa
        one     b,1,b,1,b,1,runb
        one     b,1,a,0,a,0,runc
        one     b,1,a,1,a,1,rund
        one     a,1,b,1,b,1,rune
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

table   rmb     40
        end     start
