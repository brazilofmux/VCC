* CWAI stacks the entire machine state, with E set, BEFORE it waits; the
* interrupt that ends the wait only vectors. So a FIRQ handler entered
* from CWAI finds a full frame, and its RTI restores every register. An
* interrupt that is masked must not end the wait.
* Each line prints: bytes stacked at handler entry, E bit in the stacked
* CC, 1 if A/B/X/Y/U survived the handler, interrupts taken at resume.
*   F: FIRQ, no CWAI         3 0   (control: A/B/X/Y/U are lost)
*   W: FIRQ ends CWAI       12 1
*   I: IRQ ends CWAI        12 1
*   M: masked IRQs pending,
*      then FIRQ ends CWAI  12 1   and one interrupt taken
*   N: as W in 6309 native mode: 14 bytes (6309 only)
OUTCH   equ     $A002           ; [vector] print char in A
OUTNUM  equ     $BDCC           ; Color BASIC: print D as unsigned decimal
FIRQV   equ     $010F           ; BASIC's RAM jump vectors
IRQV    equ     $010C

        org     $3000
start   pshs    cc
        orcc    #$50
        ldx     FIRQV
        ldb     FIRQV+2
        stx     savef
        stb     savef+2
        ldx     IRQV
        ldb     IRQV+2
        stx     savei
        stb     savei+2
        lda     #$7E
        sta     FIRQV
        sta     IRQV
        ldx     #handler
        stx     FIRQV+1
        stx     IRQV+1
        lda     $FF03           ; PIA 60 Hz interrupt off: GIME only
        sta     save03
        anda    #$FE
        sta     $FF03
        lda     $FF02
        clr     $FF91           ; timer counts scanlines
        lda     #$FC            ; BASIC's INIT0 plus GIME IRQ and FIRQ
        sta     $FF90
        ldu     #table
* --- F: plain FIRQ ---
        ldd     #$0020          ; FIRQ from the timer
        lbsr    arm
        andcc   #$BF
fwait   tst     count
        beq     fwait
        lbsr    record
* --- W: FIRQ ends CWAI ---
        ldd     #$0020
        lbsr    arm
        cwai    #$BF
        lbsr    record
* --- I: IRQ ends CWAI ---
        ldd     #$2000
        lbsr    arm
        cwai    #$EF
        lbsr    record
* --- M: VBORD IRQs pend, masked, long before the FIRQ ---
        ldd     #$0820
        lbsr    arm
        cwai    #$BF
        lbsr    record
        lda     #4
        sta     rows
* --- N: native mode ---
        ldd     #0
        fdb     $1043           ; COMD on a 6309, COMA on a 6809
        tstb
        beq     done
        fcb     $11,$3D,$01     ; LDMD #1
        ldd     #$0020
        lbsr    arm
        cwai    #$BF
        fcb     $11,$3D,$00     ; LDMD #0
        lbsr    record
        inc     rows
done    clr     $FF92
        clr     $FF93
        lda     $FF92
        lda     $FF93
        lda     #$CC
        sta     $FF90
        ldx     savef
        ldb     savef+2
        stx     FIRQV
        stb     FIRQV+2
        ldx     savei
        ldb     savei+2
        stx     IRQV
        stb     IRQV+2
        lda     save03
        sta     $FF03
        puls    cc              ; machine restored - now print
        ldy     #table
        ldx     #names
row     lda     ,x+
        lbsr    putc
        ldb     #4
col     pshs    b,x
        ldb     ,y+
        clra
        pshs    y
        lbsr    pnum
        puls    y
        puls    b,x
        decb
        bne     col
        lbsr    crlf
        dec     rows
        bne     row
        rts

* arm: A = $FF92 enables, B = $FF93 enables. Starts a 600-line timer and
* loads known register values; S is the caller's when it resumes.
arm     orcc    #$50
        clr     count
        clr     $FF92
        clr     $FF93
        tst     $FF92
        tst     $FF93
        sta     $FF92
        stb     $FF93
        stu     tptr
        leax    2,s
        stx     base
        lda     #$58
        sta     $FF95
        lda     #$02
        sta     $FF94           ; MSB write starts the countdown
        ldd     #$1234
        ldx     #$5678
        ldy     #$9ABC
        ldu     #$DEF0
        rts

* record: check the registers, append one row.
record  orcc    #$50
        pshs    d
        lda     count
        sta     seen
        puls    d
        clr     good
        cmpd    #$1234
        bne     rec1
        cmpx    #$5678
        bne     rec1
        cmpy    #$9ABC
        bne     rec1
        cmpu    #$DEF0
        bne     rec1
        inc     good
rec1    ldu     tptr
        lda     depth
        sta     ,u+
        lda     ebit
        sta     ,u+
        lda     good
        sta     ,u+
        lda     seen
        sta     ,u+
        rts

* One handler for both. Deliberately saves nothing.
handler sts     temp
        lda     ,s
        rola                    ; E to carry
        lda     #0
        rola
        sta     ebit
        ldd     base
        subd    temp
        stb     depth
        inc     count
        clr     $FF92           ; one shot
        clr     $FF93
        tst     $FF92
        tst     $FF93
        ldx     #0
        leay    ,x
        leau    ,x
        ldd     #0
        rti

pnum    jsr     OUTNUM
        lda     #' 
putc    jmp     [OUTCH]
crlf    lda     #13
        bra     putc
names   fcc     /FWIMN/
savef   rmb     3
savei   rmb     3
save03  rmb     1
base    rmb     2
temp    rmb     2
tptr    rmb     2
depth   fcb     0
ebit    fcb     0
good    fcb     0
seen    fcb     0
count   fcb     0
rows    fcb     0
table   rmb     20
        end     start
