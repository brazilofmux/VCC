* A CoCo 1 or 2 mode set up from the bytes at $3100: the values for $FF22, the
* SAM's V bits, $FF9C and $FF99. Video memory from $60000 holds low + 37 * high
* of each address's last 16 bits. Palette entry n is colour n. See
* tests/oldmodes.sh.
        org     $3100
vdg     fcb     $F0
samv    fcb     6
vscroll fcb     $0F
vres    fcb     $00

        org     $3000
start   orcc    #$50
        lda     #$30            $60000 up at $8000
        ldx     #$FFA4
map     sta     ,x+
        inca
        cmpa    #$33
        blo     map
        lda     #$CC            CoCo 1 and 2 video, MMU, vector RAM, standard SCS
        sta     $FF90
        ldx     #$8000
fill    tfr     x,d
        anda    #$7F
        ldb     #37
        mul
        stx     temp
        addb    temp+1
        stb     ,x+
        cmpx    #$E000
        blo     fill
        lda     vdg
        sta     $FF22
        lda     samv
        ldx     #$FFC0
        ldb     #3
bits    lsra
        bcs     set
        sta     ,x
        bra     next
set     sta     1,x
next    leax    2,x
        decb
        bne     bits
        ldx     #$FFC6          F bits 0
        ldb     #7
fbits   sta     ,x++
        decb
        bne     fbits
        clr     $FF98
        lda     vres
        sta     $FF99
        lda     vscroll
        sta     $FF9C
        lda     #$C0            screen at $60000
        sta     $FF9D
        clr     $FF9E
        clr     $FF9F
        ldx     #$FFB0
        clra
pal     sta     ,x+
        inca
        cmpa    #16
        blo     pal
        lda     #$24            not seen in these modes
        sta     $FF9A
        bra     *
temp    rmb     2
        end     start
