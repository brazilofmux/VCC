* Code that is entered at two places and changes its own next instruction, as
* the CHRGET of Color BASIC does when it crosses a page: INC of the high byte of
* an address, and then the LDA with that address. Prints O and the number of
* wrong reads.
OUTCH   equ     $A002
OUTNUM  equ     $BDCC
        org     $3000
start   pshs    cc
        orcc    #$50
        ldx     #0
        stx     wrong
        ldy     #3000
loop    ldd     #$41FF          through the start: $41FF, then $4200
        std     load+1
        jsr     get
        cmpa    #$42
        lbsr    tally
        ldb     #20             through the load alone, so that this way in
again   jsr     load            is known and hot too
        cmpa    #$42
        lbsr    tally
        decb
        bne     again
        ldd     #$42FF          and through the INC alone
        std     load+1
        clr     load+2
        jsr     high
        cmpa    #$43
        lbsr    tally
        leay    -1,y
        bne     loop
        lda     #'O
        jsr     [OUTCH]
        ldd     wrong
        jsr     OUTNUM
        lda     #13
        jsr     [OUTCH]
        puls    cc,pc
get     inc     load+2
        bne     load
high    inc     load+1
load    lda     $4100
        jmp     done
done    rts
* Z clear: one more wrong read
tally   beq     good
        ldx     wrong
        leax    1,x
        stx     wrong
good    rts
wrong   fdb     0
        org     $4100
        fcb     $41
        org     $4200
        fcb     $42
        org     $4300
        fcb     $43
        end     start
