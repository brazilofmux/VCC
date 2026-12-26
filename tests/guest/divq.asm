* DIVQ: CC's N Z V C and Q after each case of the table, in all four addressing
* modes. The cases are the dividend and the divisor. tests/divq.sh has what is
* wanted.
CHROUT  equ     $A002
DP      equ     $60

        org     $3000
start   pshs    cc,dp
        orcc    #$50            BASIC's interrupts want DP = 0
        jsr     $A928           clear the screen
        ldy     #table
next    cmpy    #tabend
        beq     done
        ldd     4,y
        std     imm+2
        std     DP*256
        std     exten
        lda     #DP
        tfr     a,dp
        ldq     ,y
        andcc   #$F0            each mode starts from other flags
imm     divq    #$1234
        bsr     show
        ldq     ,y
        orcc    #$0F
        divq    <0
        bsr     show
        ldq     ,y
        divq    4,y
        bsr     show
        ldq     ,y
        andcc   #$F0
        divq    >exten
        bsr     show
        clra
        tfr     a,dp
        lda     #'/
        jsr     [CHROUT]
        leay    6,y
        bra     next
done    puls    cc,dp,pc
* CC's low half and Q in hex; all four must be the same, so only the first and
* those that differ from it are printed
show    pshs    cc
        stq     now+1
        puls    a
        anda    #$0F
        sta     now
        ldx     ,s
        cmpx    #imm+6
        beq     keep
        ldx     #now
        ldu     #first
        ldb     #5
same    lda     ,x+
        cmpa    ,u+
        bne     print
        decb
        bne     same
        rts
keep    ldq     now
        stq     first
        lda     now+4
        sta     first+4
print   clra
        tfr     a,dp
        ldx     #now
        ldb     #5
p1      lda     ,x
        lsra
        lsra
        lsra
        lsra
        bsr     hex
        lda     ,x+
        anda    #15
        bsr     hex
        decb
        bne     p1
        lda     #'+
        jsr     [CHROUT]
        lda     #DP
        tfr     a,dp
        rts
hex     adda    #$90
        daa
        adca    #$40
        daa
        pshs    b,x
        jsr     [CHROUT]
        puls    b,x,pc
now     rmb     5
first   rmb     5
exten   rmb     2
table
        fdb     $0456,$B56A,$1001
        fdb     $4000,$0000,$7FFF
        fdb     $4000,$0000,$8000
        fdb     $3FFF,$8000,$7FFF
        fdb     $0001,$86A0,$0002
        fdb     $0001,$86A1,$FFFE
        fdb     $FFFF,$0000,$0002
        fdb     $FFFE,$FFFE,$0002
        fdb     $0000,$FFFE,$0002
        fdb     $0001,$0000,$0002
        fdb     $0001,$FFFE,$0002
        fdb     $0002,$0000,$0002
        fdb     $FFFE,$0000,$0002
        fdb     $FFFD,$FFFE,$0002
        fdb     $8000,$0000,$FFFF
        fdb     $8000,$0000,$0001
        fdb     $0000,$0005,$0007
        fdb     $0000,$0007,$0003
        fdb     $FFFF,$FFF9,$0003
        fdb     $0000,$0007,$FFFD
        fdb     $0000,$0000,$0009
        fdb     $0000,$0008,$0003
        fdb     $0000,$0009,$0003
        fdb     $0000,$FFFF,$0001
        fdb     $0002,$FFFD,$0003
tabend  equ     *
        end     start
