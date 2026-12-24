* Lines in a frame, and the first line of the picture and of the border after
* it, with the 50 Hz bit switched on and off at given lines. Until it is
* switched on the height is the setting with no picture, where that is asked
* for. See tests/fifty.sh for what is wanted.
PRINT   equ     $BDCC           D in decimal
CHROUT  equ     $A002

        org     $3000
start   pshs    cc
        orcc    #$50
        lda     $FF01           horizontal and field sync only
        pshs    a
        anda    #$FE
        sta     $FF01
        lda     $FF03
        pshs    a
        anda    #$FE
        sta     $FF03
        ldu     #cases
next    ldd     ,u
        cmpd    #$FFFF
        beq     done
        sta     $FFD9
        bsr     frame           one to settle, one to count
        bsr     frame
        clr     $FF98
        clr     $FF99
        sta     $FFD8
        ldd     lines
        lbsr    show
        ldd     first
        lbsr    show
        ldd     last
        lbsr    show
        leau    5,u
        bra     next
done    puls    a
        sta     $FF03
        puls    a
        sta     $FF01
        lda     $FF00
        lda     $FF02
        clr     $FF93
        puls    cc,pc

frame   ldd     #0
        std     first
        std     last
        ldx     #0
        lda     $FF02
fsync   tst     $FF03
        bpl     fsync
        lda     $FF02
        lda     $FF00
        lda     4,u
        sta     $FF99
        ldd     ,u              on from the first line?
        beq     on
        clr     $FF98
        bra     line
on      lda     #$08
        sta     $FF98
line    tst     $FF03
        bmi     end
        tst     $FF01
        bpl     line
        lda     $FF00
        leax    1,x
        cmpx    ,u
        bne     off
        clr     $FF99
        lda     #$08
        sta     $FF98
off     cmpx    2,u
        bne     look
        clr     $FF98
look    clr     $FF93           is it the vertical border now?
        lda     $FF93
        lda     #$08
        sta     $FF93
        bita    $FF93
        bne     border
        ldd     first
        bne     line
        stx     first
        bra     line
border  ldd     first
        beq     line
        ldd     last
        bne     line
        stx     last
        bra     line
end     stx     lines
        rts

show    pshs    u
        jsr     PRINT
        lda     #32
        jsr     [CHROUT]
        puls    u,pc

* on at, off at, $FF99 before that
cases   fdb     1000,1000       60 Hz
        fcb     0
        fdb     0,1000          50 Hz
        fcb     0
        fdb     60,90           no picture, then 50 Hz for 30 lines
        fcb     $40
        fdb     250,1000        50 Hz late: the frame is long all the same
        fcb     0
        fdb     0,250           off in time for a 60 Hz end
        fcb     0
        fdb     0,280           off too late for that
        fcb     0
        fdb     0,290
        fcb     0
        fdb     0,313           past the bits of 261, too soon for those of 312
        fcb     0
        fdb     $FFFF
lines   fdb     0
first   fdb     0
last    fdb     0
        end     start
