* GIME-X probe (run with [CPU] GimeX=1). Prints
*   V version, from $FFEF
*   D four bytes copied with the $FFE1-$FFE9 data port, summed
*   P a hot subroutine's answer before and after the data port patches it:
*     cached or compiled code must see the write
*   E $FFE4-$FFE6 source pointer (low 16 bits) after four reads
* then waits for a key and shows 256 colors, one per byte, on every line.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
POLCAT  equ     $A000
* BASIC maps logical $0000-$7FFF to physical $070000 up.
HI      equ     $07

        org     $3000
start   lda     #'V
        ldb     $FFEF
        lbsr    show
* --- D: copy src to dst, 16 bits at a time ---
        lda     #HI
        sta     $FFE1
        sta     $FFE4
        ldd     #dst
        std     $FFE2
        ldd     #src
        std     $FFE5
        lda     #3              ; both pointers step
        sta     $FFE7
        ldd     $FFE8
        std     $FFE8
        ldd     $FFE8
        std     $FFE8
        ldd     $FFE5
        std     ptr
        clrb
        ldx     #dst
        lda     #4
sum     addb    ,x+
        deca
        bne     sum
        lda     #'D
        lbsr    show
* --- P: patch code that has run often enough to be compiled ---
        lbsr    hot
        lda     #'P
        lbsr    show
        lda     #HI
        sta     $FFE1
        ldd     #hotval+1
        std     $FFE2
        lda     #7
        sta     $FFE8
        lbsr    hot
        lda     #'P
        lbsr    show
        lda     #'E
        ldx     ptr
        leax    -src,x
        tfr     x,d
        lda     #'E
        lbsr    show
key     jsr     [POLCAT]
        beq     key
* --- 256 colors, 320 bytes a row, at physical $060000 ---
        orcc    #$50
        lda     #$06
        sta     $FFE1
        ldd     #0
        std     $FFE2
        lda     #1
        sta     $FFE7
        ldy     #192
row     ldx     #320
        clra
col     sta     $FFE8
        inca
        leax    -1,x
        bne     col
        leay    -1,y
        bne     row
        lda     #$4C
        sta     $FF90
        lda     #$C0            ; graphics, long rows, one line per row
        sta     $FF98
        lda     #$07            ; 192 lines, 320 bytes, 256 colors
        sta     $FF99
        clr     $FF9A
        clr     $FF9C
        clr     $FF9F
        ldd     #$C000          ; $060000 / 8
        std     $FF9D
done    bra     done

* 2000 calls; the last answer in B
hot     ldx     #2000
hot1    bsr     hotval
        leax    -1,x
        bne     hot1
        rts
hotval  ldb     #3
        rts

show    pshs    b
        jsr     [OUTCH]
        puls    b
        clra
        jsr     OUTNUM
        lda     #$0D
        jmp     [OUTCH]

src     fcb     1,20,100,30
dst     fcb     0,0,0,0
ptr     fdb     0
        end     start
