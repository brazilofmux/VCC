* Colour changes at every place along a line. On each line, wait for horizontal
* sync, then write two colours in turn to one register, as fast as can be. The
* picture is all palette 0. The bytes at $3100: $FF98, $FF99, the low byte of
* the register ($9A the border, $B0 palette 0), and the speed ($D8 or $D9). See
* tests/dots.sh.
        org     $3100
mode    fcb     $80,$15
reg     fcb     $B0
speed   fcb     $D8

        org     $3000
start   orcc    #$50
        lda     $FF03           no interrupts, flags on the falling edge
        anda    #$FE
        sta     $FF03
        lda     $FF01
        anda    #$FC
        sta     $FF01
        lda     #$4C            CoCo 3 video, MMU
        sta     $FF90
        ldx     #$4000          nothing but palette 0, at $74000
clear   clr     ,x+
        cmpx    #$7000
        blo     clear
        ldd     mode
        std     $FF98
        clr     $FF9A
        clr     $FFB0
        clr     $FF9C
        ldd     #$E800
        std     $FF9D
        clr     $FF9F
        ldx     #$FF00
        ldb     speed
        abx
        sta     ,x
        ldy     #$FF00
        ldb     reg
        clra
        leay    d,y
        ldd     #$2409          red and blue
        ldx     #$FF00
line    tst     ,x
wait    tst     1,x
        bpl     wait
        sta     ,y
        stb     ,y
        sta     ,y
        stb     ,y
        sta     ,y
        stb     ,y
        sta     ,y
        stb     ,y
        bra     line
        end     start
