* When the GIME decides whether a row of the picture is over. $FF98 = $87 repeats
* one row down the screen. Each line here writes $80 (a row a line) and $87 again
* 4 cycles later, and does so a CPU cycle later than the line above. Where the
* chip looks between the two writes, the picture goes on by a row: a longer bar.
* $3100 is $FF99, $3101 the bytes in a row of that mode, $3102 is 0 for 0.89 MHz.
        org     $3100
mode    fcb     $1E
pitch   fcb     160
speed   fcb     1

        org     $3200
start   orcc    #$50
        lds     #$2F00
        lda     #$4C            native video, MMU
        sta     $FF90
        clra
        sta     $FF91
        lda     #$34            no interrupts from the second PIA's side
        sta     $FF03
        lda     #$30            screen at $60000, $4000 to the CPU
        sta     $FFA2
        ldx     #$4000          row n: n * 2 bytes of $FF, the rest 0
        clr     ,-s             n
fill    lda     ,s
        lsla
        sta     ,-s             bytes to set
        ldb     pitch
fill1   clra
        tst     ,s
        beq     fill2
        dec     ,s
        coma
fill2   sta     ,x+
        decb
        bne     fill1
        leas    1,s
        inc     ,s
        lda     ,s
        cmpa    #8
        bne     fill
        leas    1,s
        ldx     #$FFB0          colours: 0 black, all others white
        clr     ,x+
        lda     #$3F
pal     sta     ,x+
        cmpx    #$FFC0
        bne     pal
        clra
        sta     $FF9A
        sta     $FF9C
        sta     $FF9E
        sta     $FF9F
        lda     #$C0
        sta     $FF9D
        lda     mode
        sta     $FF99
        lda     speed
        beq     slow
        sta     $FFD9           1.79 MHz
slow
        lda     #$35            horizontal sync, for SYNC only
        sta     $FF01
        lda     #$FF
        tfr     a,dp
        setdp   $FF
        ldd     #$8087
        stb     <$98
frame   ldx     #100            lines from field sync
        tst     <$02
wait    tst     <$03
        bpl     wait
        tst     <$00
skip    sync
        tst     <$00
        leax    -1,x
        bne     skip
        sync                    one row for certain: the line before the sweep
        tst     <$00
        sta     <$98
        sync
        tst     <$00
        mul
        mul
        ldd     #$8087
        stb     <$98
        sync                    0 cycles later
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    2 cycles later
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    3 cycles later
        brn     *
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    4 cycles later
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    5 cycles later
        brn     *
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    6 cycles later
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    7 cycles later
        brn     *
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    8 cycles later
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    9 cycles later
        brn     *
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    10 cycles later
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    11 cycles later
        brn     *
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    12 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    13 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    14 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    15 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    16 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    17 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    18 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    19 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    20 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    21 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    22 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    23 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    24 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    25 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    26 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    27 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    28 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    29 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    30 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    31 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    32 cycles later
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        sync                    33 cycles later
        brn     *
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        nop
        sta     <$98
        stb     <$98
        tst     <$00
        jmp     frame
        end     start
