* When the start address and the vertical scroll are taken. Every frame, at
* 1.79 MHz: wait for field sync with SYNC, let DELAY cycles pass, write, and
* put the old value back in the middle of the picture. 225 lines.
* MODE: 0 = $FF9D, from a page of colour 1 to one of colour 2
*       1 = $FF9C, from 0 to 4, with rows of 8 lines
* DELAY: cycles from the end of SYNC to the write itself, the last cycle of the
* STA; 36 or more. Never returns. See tests/startadr.sh.
        org     $3000
start   lbra    go
mode    fcb     0               ; 12291
delay   fdb     400             ; 12292, 12293
go      orcc    #$50
        lda     $FF03           ; field sync, falling edge, can end a SYNC
        anda    #$FC
        ora     #$01
        sta     $FF03
        lda     $FF01
        anda    #$FC
        sta     $FF01
        lda     #$20            ; two pages of colour: blocks $20-$23, $24-$27
fill    pshs    a
        sta     $FFA2
        ldb     #$55
        cmpa    #$24
        blo     fset
        ldb     #$AA
fset    ldx     #$4000
        tfr     b,a
floop   std     ,x++
        cmpx    #$6000
        blo     floop
        puls    a
        inca
        cmpa    #$28
        blo     fill
        tst     mode
        beq     noscrl
* for the scroll: rows of colour 1 and 2 in turn, 128 bytes a row
        lda     #$20
        sta     $FFA2
        ldx     #$4000
        ldd     #$5555
sloop   ldy     #64
sl1     std     ,x++
        leay    -1,y
        bne     sl1
        coma
        comb
        cmpx    #$6000
        blo     sloop
noscrl  lda     #$3A
        sta     $FFA2
        lda     #$09
        sta     $FF9A
        clr     $FFB0
        lda     #$24
        sta     $FFB1
        lda     #$12
        sta     $FFB2
        lda     #$4C
        sta     $FF90
        lda     #$83            ; graphics, 8 lines a row
        sta     $FF98
        lda     #$79            ; 225 lines, 128 bytes, 4 colours
        sta     $FF99
        clr     $FF9C
        clr     $FF9F
        ldd     #$8000          ; block $20
        std     $FF9D
        sta     $FFD9
* DELAY is 6 (LDX) + 8 n (the loop) + 3 (JMP) + 2 to 9 (a tail) + 5 (LDA) + 4
* (STA), so DELAY - 20 is 8 n + 0 to 7.
        ldd     delay
        subd    #20
        pshs    b
        lsra
        rorb
        lsra
        rorb
        lsra
        rorb
        std     loops
        puls    b
        andb    #7
        aslb
        ldy     #tails
        ldy     b,y
        ldu     #$FF9D
        lda     #$90            ; block $24
        tst     mode
        beq     isaddr
        leau    -1,u
        lda     #4
isaddr  sta     value
frame   lda     $FF02
        sync
        ldx     loops           ; 6
dloop   leax    -1,x            ; 5
        bne     dloop           ; 3
        jmp     ,y              ; 3
t7      nop                     ; 2 each
t5      nop
t3      nop
t1      brn     t1              ; 3
        lda     value
        sta     ,u
        bra     after
t6      nop
t4      nop
t2      nop
t0      nop
        lda     value
        sta     ,u
after   ldx     #1300           ; into the picture
aloop   leax    -1,x
        bne     aloop
        lda     #$80
        tst     mode
        beq     back
        clra
back    sta     ,u
        lda     $FF02
        lbra    frame
tails   fdb     t0,t1,t2,t3,t4,t5,t6,t7
loops   fdb     0
value   fcb     0
        end     start
