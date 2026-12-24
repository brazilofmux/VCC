* Opcodes Motorola doesn't list for the 6809. Each case is a line of the table:
* CC, A, B, the byte at DAT, how many bytes of code, the code. It runs with
* DP = $60, X = $ABCD, Y = $1234 and U = $5678 and prints CC, A, B and DAT after
* it, then the three bytes after the opcode (a store immediate writes one). See
* tests/undoc.sh for what is wanted.
CHROUT  equ     $A002
DAT     equ     $6040
RUN     equ     $6000

        org     $3000
start   pshs    cc,dp
        orcc    #$50
        lda     $FF03           no vertical interrupt: $18 can clear the
        pshs    a               masks, and one would leave E set
        anda    #$FE
        sta     $FF03
        lda     $FF02           drop one that is waiting
        lda     #$7E            catch SWI2 and FIRQ
        sta     $0103
        sta     $010F
        ldd     #caught
        std     $0104
        std     $0110
        ldy     #table
next    lda     ,y
        cmpa    #$FF
        lbeq    done
        ldd     ,y++
        std     ccin            CC and A
        ldd     ,y++
        sta     bin
        stb     DAT
        ldb     ,y+
        ldx     #RUN
copy    lda     ,y+
        sta     ,x+
        decb
        bne     copy
        lda     #$7E            JMP back
        sta     ,x+
        ldd     #back
        std     ,x
        sty     tabp
        sts     stk
        lda     #$60
        tfr     a,dp
        ldx     #$ABCD
        ldy     #$1234
        ldu     #$5678
        lda     ccin
        pshs    a
        lda     ain
        ldb     bin
        puls    cc
        jmp     RUN
* After $10 $3E or $11 $3E: A = the CC that was saved, B = the low byte of PC
caught  lda     ,s
        ldb     11,s
        leas    12,s
back    pshs    cc,a,b
        orcc    #$50
        clra
        tfr     a,dp
        lda     ,s
        lbsr    hex
        lda     1,s
        lbsr    hex
        lda     2,s
        lbsr    hex
        lda     DAT
        lbsr    hex
        lda     RUN+1
        lbsr    hex
        lda     RUN+2
        lbsr    hex
        lda     RUN+3
        lbsr    hex
        lda     #$20
        jsr     [CHROUT]
        lds     stk
        ldy     tabp
        lbra    next
done    puls    a
        sta     $FF03
        puls    cc,dp,pc

hex     pshs    a
        lsra
        lsra
        lsra
        lsra
        bsr     digit
        puls    a
        anda    #$0F
digit   adda    #$30
        cmpa    #$39
        bls     out
        adda    #7
out     jmp     [CHROUT]

ccin    fcb     0
ain     fcb     0
bin     fcb     0
tabp    fdb     0
stk     fdb     0

table   fcb     $50,$11,$22,$05,2,$01,$40       NEG <
        fcb     $50,$11,$22,$05,2,$02,$40       NEG <, C clear
        fcb     $51,$11,$22,$05,2,$02,$40       COM <, C set
        fcb     $50,$11,$22,$05,2,$05,$40       LSR <
        fcb     $50,$11,$22,$00,2,$0B,$40       DEC < of 0, C clear
        fcb     $50,$11,$22,$80,2,$0B,$40       DEC < of $80, V and C set
        fcb     $51,$81,$22,$05,2,$4E,$12       CLRA, C stays
        fcb     $50,$81,$22,$05,2,$5E,$12       CLRB
        fcb     $50,$81,$01,$05,2,$55,$12       LSRB
        fcb     $50,$01,$01,$05,3,$75,$60,$40   LSR >
        fcb     $50,$01,$01,$05,3,$7B,$60,$40   DEC >
        fcb     $50,$11,$22,$05,2,$87,$77       STA #
        fcb     $57,$11,$22,$05,3,$8F,$01,$02   STX #
        fcb     $57,$11,$22,$05,3,$CF,$01,$02   STU #
        fcb     $50,$11,$22,$05,4,$10,$8F,$01,$02 STY #
        fcb     $5F,$11,$22,$05,2,$38,$F5       ANDCC
        fcb     $7F,$11,$22,$05,2,$1B,$12       NOP
        fcb     $5F,$11,$22,$05,2,$18,$12       $18 before NOP
        fcb     $15,$11,$22,$05,3,$18,$4C,$12   $18 before INCA
        fcb     $50,$11,$22,$05,2,$10,$4C       INCA behind $10
        fcb     $50,$11,$22,$05,3,$11,$86,$33   LDA # behind $11
        fcb     $50,$11,$22,$05,4,$10,$11,$86,$33 behind both
        fcb     $50,$FF,$FF,$05,4,$10,$C3,$00,$01 ADDD # for the flags, D stays
        fcb     $50,$11,$22,$05,4,$11,$C3,$00,$88 the same with $FF78 of U
        fcb     $50,$9A,$22,$05,2,$19,$12       DAA of $9A: 0, C and V set
        fcb     $50,$7F,$22,$05,2,$19,$12       DAA of $7F: $85, V set
        fcb     $50,$11,$22,$05,2,$10,$3E       SWI2 but for E
        fcb     $50,$11,$22,$05,2,$11,$3E       the same with FIRQ's vector
        fcb     $FF
        end     start
