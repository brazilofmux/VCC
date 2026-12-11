* Floppy end-of-sector NMI. Reads 18 sectors with the copy loop that
* NitrOS-9's boot_1773 uses: nothing ends it but the NMI, which has to
* come straight after the read that finishes the sector. Taken any later,
* the loop stores a 257th byte. Prints N, then the fewest and most bytes
* stored for a sector, both of which must be 256.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
NMIV    equ     $0109           ; BASIC's RAM jump vector

        org     $3000
start   orcc    #$50
        ldx     NMIV
        stx     save
        lda     NMIV+2
        sta     save+2
        lda     #$7E
        ldx     #done
        sta     NMIV
        stx     NMIV+1
        ldy     #$FF40
        lda     #$09            ; drive 0, motor; NMI off for the seek
        sta     ,y
        clr     8,y             ; restore to track 0
        lbsr    pause
ready   lda     8,y
        bita    #1
        bne     ready
        lda     #1
        sta     sector

next    lda     sector
        sta     $0A,y
        lda     #$29            ; NMI on
        sta     ,y
        lbsr    pause
        lda     #$80            ; read a sector
        sta     8,y
        sts     stack
        ldx     #buffer
        lda     #$A9            ; and halt until each byte is ready
        sta     ,y
        nop
        nop
loop    lda     $0B,y
        sta     ,x+
        nop
        bra     loop

done    lds     stack           ; the NMI: X has the last address
        lda     8,y
        tfr     x,d
        subd    #buffer
        cmpd    least
        bhs     notless
        std     least
notless cmpd    most
        bls     notmore
        std     most
notmore inc     sector
        lda     sector
        cmpa    #19
        lbne    next

        clr     ,y
        ldx     save
        stx     NMIV
        lda     save+2
        sta     NMIV+2
        andcc   #$AF
        lda     #'N
        jsr     [OUTCH]
        ldd     least
        jsr     OUTNUM
        lda     #$20
        jsr     [OUTCH]
        ldd     most
        jsr     OUTNUM
        lda     #$0D
        jsr     [OUTCH]
        rts

pause   ldx     #200
wait    leax    -1,x
        bne     wait
        rts

save    rmb     3
stack   rmb     2
sector  rmb     1
least   fdb     $FFFF
most    fdb     0
buffer  rmb     512
        end     start
