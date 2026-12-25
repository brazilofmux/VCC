* A graphics screen set up from the bytes at $3100: the values for $FF99, $FF9E
* and $FF98. Video memory from $60000 holds low + 37 * high of each
* address's last 16 bits. Palette entry n is colour n. See tests/narrow.sh.
        org     $3100
vres    fcb     $0C
start9e fcb     $00
vmode   fcb     $81

        org     $3000
start   orcc    #$50
        lda     #$30            $60000 up at $8000
        ldx     #$FFA4
map     sta     ,x+
        inca
        cmpa    #$33
        blo     map
        lda     #$4C            native video, MMU, vector RAM, standard SCS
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
        lda     vmode
        sta     $FF98
        lda     vres
        sta     $FF99
        lda     #$24            border red
        sta     $FF9A
        clr     $FF9C
        lda     #$C0            screen at $60000
        sta     $FF9D
        lda     start9e
        sta     $FF9E
        clr     $FF9F
        ldx     #$FFB0
        clra
pal     sta     ,x+
        inca
        cmpa    #16
        blo     pal
        bra     *
temp    rmb     2
        end     start
