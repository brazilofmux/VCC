* How many cycles instructions take. Each is repeated in a loop that counts
* its turns from one field sync to the next at 1.79 MHz. EXEC 12288 is what a
* 6809 has too, EXEC 12291 the rest in the 6309's emulation mode and EXEC 12294
* all of them in its native mode. See tests/cycles.sh for what is wanted.
PRINT   equ     $BDCC           D in decimal
CHROUT  equ     $A002
WORDLO  equ     $01             the low byte of word, in its page

        org     $3000
        lbra    both
        lbra    only63
        lbra    native

both    clrb
        ldu     #tests
        bra     run
only63  clrb
        ldu     #tests63
        bra     run
native  ldb     #1
        ldu     #tests
run     stb     mode
        pshs    cc,dp
        orcc    #$50
        lda     #$3F
        tfr     a,dp
        lda     $FF01           field sync only
        pshs    a
        anda    #$FE
        sta     $FF01
        lda     $FF03
        pshs    a
        ora     #$01
        sta     $FF03
next    ldy     ,u++
        bne     time
        lda     mode            in native mode on through the second list
        beq     done
        cmpu    #tests63
        beq     next
done    puls    a
        sta     $FF03
        puls    a
        sta     $FF01
        lda     $FF02
        puls    cc,dp,pc

time    pshs    u
        ldu     #word
        lda     mode
        beq     emu
        ldmd    #1
emu     sta     $FFD9
        lda     $FF02
        sync
        lda     $FF02
        ldx     #0
        jsr     ,y
        sta     $FFD8
        lda     mode
        beq     show
        ldmd    #0
show    ldb     #0
        tfr     b,dp            BASIC's
        tfr     x,d
        jsr     PRINT
        lda     #32
        jsr     [CHROUT]
        lda     #$3F
        tfr     a,dp
        puls    u
        bra     next

sub     rts

* LDY #
t0      leax    1,x
        ldy     #5
        ldy     #5
        ldy     #5
        ldy     #5
        lda     $FF03
        lbpl    t0
        rts

* RTS
t1      leax    1,x
        bsr     sub
        bsr     sub
        bsr     sub
        bsr     sub
        lda     $FF03
        lbpl    t1
        rts

* LBEQ taken
t2      leax    1,x
        clra
        lbeq    *+4
        clra
        lbeq    *+4
        clra
        lbeq    *+4
        clra
        lbeq    *+4
        lda     $FF03
        lbpl    t2
        rts

* LBNE not
t3      leax    1,x
        clra
        lbne    *+4
        clra
        lbne    *+4
        clra
        lbne    *+4
        clra
        lbne    *+4
        lda     $FF03
        lbpl    t3
        rts

* LBHS taken
t4      leax    1,x
        clrb
        lbhs    *+4
        clrb
        lbhs    *+4
        clrb
        lbhs    *+4
        clrb
        lbhs    *+4
        lda     $FF03
        lbpl    t4
        rts

* LBNE loop
t5      leax    1,x
        ldb     #3
l5a      decb
        lbne    l5a
        ldb     #3
l5b      decb
        lbne    l5b
        ldb     #3
l5c      decb
        lbne    l5c
        ldb     #3
l5d      decb
        lbne    l5d
        lda     $FF03
        lbpl    t5
        rts

* [address]
t6      leax    1,x
        lda     [ptr]
        lda     [ptr]
        lda     [ptr]
        lda     [ptr]
        lda     $FF03
        lbpl    t6
        rts

* LDW #
t7      leax    1,x
        ldw     #5
        ldw     #5
        ldw     #5
        ldw     #5
        lda     $FF03
        lbpl    t7
        rts

* ADDD ext
t8      leax    1,x
        addd    word
        addd    word
        addd    word
        addd    word
        lda     $FF03
        lbpl    t8
        rts

* DECF
t9      leax    1,x
        decf
        decf
        decf
        decf
        lda     $FF03
        lbpl    t9
        rts

* AIM ,U
t10     leax    1,x
        aim     #$FF,,u
        aim     #$FF,,u
        aim     #$FF,,u
        aim     #$FF,,u
        lda     $FF03
        lbpl    t10
        rts

* OIM ,U
t11     leax    1,x
        oim     #0,,u
        oim     #0,,u
        oim     #0,,u
        oim     #0,,u
        lda     $FF03
        lbpl    t11
        rts

* DIVD <
t12     leax    1,x
        clrd
        divd    <WORDLO
        clrd
        divd    <WORDLO
        clrd
        divd    <WORDLO
        clrd
        divd    <WORDLO
        lda     $FF03
        lbpl    t12
        rts

* DIVD ext
t13     leax    1,x
        clrd
        divd    word+1
        clrd
        divd    word+1
        clrd
        divd    word+1
        clrd
        divd    word+1
        lda     $FF03
        lbpl    t13
        rts

* DIVQ ,U
t14     leax    1,x
        clrd
        clrw
        divq    ,u
        clrd
        clrw
        divq    ,u
        clrd
        clrw
        divq    ,u
        clrd
        clrw
        divq    ,u
        lda     $FF03
        lbpl    t14
        rts

* DIVQ ext
t15     leax    1,x
        clrd
        clrw
        divq    word
        clrd
        clrw
        divq    word
        clrd
        clrw
        divq    word
        clrd
        clrw
        divq    word
        lda     $FF03
        lbpl    t15
        rts

tests
        fdb     t0
        fdb     t1
        fdb     t2
        fdb     t3
        fdb     t4
        fdb     t5
        fdb     t6
        fdb     0
tests63
        fdb     t7
        fdb     t8
        fdb     t9
        fdb     t10
        fdb     t11
        fdb     t12
        fdb     t13
        fdb     t14
        fdb     t15
        fdb     0

mode    fcb     0
        org     $3F00           a page of its own, for direct addressing
word    fdb     3
ptr     fdb     word
        end     $3000
