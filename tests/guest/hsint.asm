* GIME horizontal interrupt. Counts HSYNC FIRQs over ten frames and
* prints the total (263 lines each, so 2630, give or take one at either
* end), then draws with them forever: SYNC wakes a fixed time after the
* interrupt, so a red band in the border marks where it fired. Entered
* at start+3 the band is in palette 0, the 40 column background; at
* start+6 a FIRQ handler draws it, so it includes the interrupt entry.
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
FIRQV   equ     $010F           ; BASIC's RAM jump vector
HRWIDTH equ     $E7             ; BASIC: 0 for 32 columns

        org     $3000
start   lbra    begin
        lbra    text
        inc     vector
        bra     begin
text    lda     #$B0
        sta     red+2
        sta     black+2
begin   orcc    #$50
        ldx     FIRQV
        stx     save
        lda     FIRQV+2
        sta     save+2
        lda     #$7E
        sta     FIRQV
        ldx     #count1
        stx     FIRQV+1
        lda     #$DC            ; BASIC's INIT0 plus GIME FIRQ
        tst     HRWIDTH
        beq     init
        lda     #$5C            ; the same without CoCo 2 mode
init    sta     $FF90
        sta     $FFD9           ; fast: the handler must fit in a line
        clr     $FF92
        lda     $FF93
        lda     #$10            ; HSYNC FIRQ
        sta     $FF93
        lbsr    vsync
        ldd     #0
        std     count
        andcc   #$BF
        ldb     #10
frames  lbsr    vsync
        decb
        bne     frames
        orcc    #$50
        clr     $FF93           ; BASIC unmasks to print on 40 columns
        tst     $FF93
        ldx     save
        stx     FIRQV
        lda     save+2
        sta     FIRQV+2
        sta     $FFD8
        lda     #'H
        jsr     [OUTCH]
        ldd     count
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        orcc    #$50
        lda     $FF03           ; PIA 60 Hz interrupt off: left pending, it
        anda    #$FE            ; would end every SYNC at once
        sta     $FF03
        tst     $FF02
        tst     HRWIDTH
        bne     arm
        ldd     #$0300          ; 32 columns, but as a CoCo 3 mode: $FF9A does
        std     $FF98           ; nothing in the others
        lda     #$5C
        sta     $FF90
arm     lda     #$10
        sta     $FF93
        lda     #$24            ; red
        tst     vector
        bne     byfirq
line    tst     $FF93           ; acknowledge
        sync                    ; FIRQ is masked, so just carry on
        ldb     #5              ; 27 cycles
delay   decb
        bne     delay
red     sta     $FF9A
black   stb     $FF9A           ; black
        bra     line

byfirq  ldb     #$7E
        stb     FIRQV
        ldx     #draw1
        stx     FIRQV+1
        clrb
        tst     $FF93
        andcc   #$BF
spin    leax    ,x              ; a long run of short instructions
        leax    ,x
        leax    ,x
        leax    ,x
        leax    ,x
        leax    ,x
        leax    ,x
        leax    ,x
        bra     spin

draw1   sta     $FF9A
        stb     $FF9A
        tst     $FF93
        rti

vsync   tst     $FF02           ; clear the field sync flag
vwait   tst     $FF03
        bpl     vwait
        rts

count1  tst     $FF93
        inc     count+1
        bne     count2
        inc     count
count2  rti

save    rmb     3
count   rmb     2
vector  fcb     0
        end     start
