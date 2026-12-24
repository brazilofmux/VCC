* The GIME's horizontal border, sampled at 1.79 MHz: wake at horizontal sync,
* wait, enable the interrupt in $FF92 and read its flag. Prints how many of the
* 114 waits, a cycle apart, find it set, and the first that does after one that
* doesn't. Then $FF03 after CLR $FF02, and after a load of $FF02, $FF06, $FF0A
* and $FF1E, field sync having come before each. See tests/hbflag.sh.
CHROUT  equ     $A002
        org     $3000
start   orcc    #$50
        sta     $FFD9
        lda     $FF01
        ora     #1
        sta     $FF01           horizontal sync through the PIA
        clr     count
        clr     first
        clr     wait
        lda     #$FF
        sta     last            the wait before the first is not known
next    clr     $FF92
        lda     $FF92
        lda     $FF02
fs      tst     $FF03
        bpl     fs
        lda     $FF02
        lda     $FF00
        sync
        lda     $FF00
        ldb     wait            half of it in NOPs, and a branch that takes
        lsrb                    a cycle more if there is one left over
        lbcs    odd
odd     negb
        ldx     #slide+57
        leax    b,x
        jmp     ,x
slide   fill    $12,57
        lda     #$10
        sta     $FF92
        ldb     $FF92
        andb    #$10
        beq     no
        inc     count
        tst     last
        bne     yes
        lda     wait
        sta     first
yes     lda     #$FF
        bra     keep
no      clra
keep    sta     last
        inc     wait
        lda     wait
        cmpa    #114
        lblo    next
        clr     $FF92
        lda     $FF01
        anda    #$FE
        sta     $FF01
        lda     $FF00
        sta     $FFD8
        lda     count
        bsr     hex
        lda     first
        bsr     hex
        bsr     fresh
        clr     $FF02
        bsr     show
        bsr     fresh
        lda     $FF02
        bsr     show
        bsr     fresh
        lda     $FF06
        bsr     show
        bsr     fresh
        lda     $FF0A
        bsr     show
        bsr     fresh
        lda     $FF1E
        bsr     show
done    bra     done
fresh   lda     $FF02           a flag that has just been set again
f1      tst     $FF03
        bpl     f1
        rts
show    lda     $FF03
        anda    #$80
hex     pshs    a
        lsra
        lsra
        lsra
        lsra
        bsr     digit
        puls    a
        anda    #15
digit   adda    #'0
        cmpa    #'9
        bls     d1
        adda    #7
d1      jmp     [CHROUT]
wait    rmb     1
last    rmb     1
count   rmb     1
first   rmb     1
        end     start
