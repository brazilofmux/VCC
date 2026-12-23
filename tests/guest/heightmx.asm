* Height settings ($FF99 bits 6-5) changed inside the frame, on every frame.
* The case number is at $3100 (12544). EXEC runs it for ever; EXEC 12291 runs
* it for 100 frames and prints in how many the vertical border interrupt
* flag came. Border blue, picture anything else. See tests/heightmx.sh.
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal

        org     $3000
start   lbra    forever
        lbra    counted

forever orcc    #$50
        ldd     #0
        std     frames
        lbra    run

counted pshs    cc
        orcc    #$50
        ldd     #110            ; ten to settle
        std     frames
        lbsr    run
        lda     #$CC            ; BASIC's 32 column screen
        sta     $FF90
        clr     $FF98
        clr     $FF99
        clr     $FF92
        ldd     #$D800
        std     $FF9D
        ldx     #0              ; let a frame end, so that it starts afresh
cwait   leax    -1,x
        bne     cwait
        lda     $FF03
        ora     #1
        sta     $FF03
        puls    cc
        clra
        ldb     count
        jmp     OUTNUM
        rmb     $3100-*
case    fcb     0
frames  fdb     0
count   fcb     0

run     lda     $FF03           ; field sync falling edge, no irq
        anda    #$FC
        sta     $FF03
        lda     $FF01           ; hsync falling edge, no irq
        anda    #$FC
        sta     $FF01
        ldx     #$FFB0          ; no palette is the border's colour
        lda     #$3F
pal     sta     ,x+
        cmpx    #$FFC0
        blo     pal
        lda     #$09
        sta     $FF9A
        lda     #$4C            ; CoCo 3 mode
        sta     $FF90
        lda     #$80
        sta     $FF98
        lda     #$08            ; vertical border flag
        sta     $FF92
        clr     $FF9C
        clr     $FF9F
        ldd     #$C000
        std     $FF9D
        clr     count
        lda     case
        ldb     #6
        mul
        addd    #cases
        tfr     d,u

frame   lda     $FF02
fwait   lda     $FF03
        bpl     fwait
        lda     ,u              ; setting from line 0
        sta     $FF99
        lda     $FF92
        bita    #$08
        beq     noflag
        ldd     frames
        cmpd    #100
        bhi     noflag
        inc     count
noflag  ldd     frames
        beq     go
        subd    #1
        std     frames
        beq     done
go      ldb     1,u             ; line of the first change
        beq     frame
        lda     2,u
        bsr     change
        ldb     3,u             ; lines on to the second
        beq     frame
        lda     4,u
        bsr     change
        bra     frame
done    rts

* wait for B hsyncs, then write A to $FF99
change  pshs    a
        lda     $FF00
hwait   lda     $FF01
        bpl     hwait
        lda     $FF00
        decb
        bne     hwait
        puls    a
        sta     $FF99
        rts

* setting, line - 1, setting, lines on, setting, 0
H192    equ     $1E
H200    equ     $3E
HNONE   equ     $5E
H225    equ     $7E
cases   fcb     H192,0,0,0,0,0
        fcb     H225,0,0,0,0,0
        fcb     H225,99,H192,0,0,0
        fcb     H192,99,H225,0,0,0
        fcb     H192,99,HNONE,145,H225,0
        fcb     H192,99,HNONE,145,H192,0
        fcb     HNONE,119,H192,0,0,0
        fcb     H225,240,H192,0,0,0
        fcb     H192,34,H225,0,0,0
        end     start
