#include "pioc_ruleset.asm"
    dw 0x0000                   ;
    jmp main_init


main_init:      ;
    movl 0xDA
    mova SFR_DATA_EXCH
d:
    call delay_loop
    inc SFR_DATA_EXCH, F
    jmp d
;     First take over the IO pins and configure them as inputs ;
;     First set Port 1 (19) as 0, we *never* want it high
    mova2f 0

;    SFP_PORT_DIR
;    Set everything to input
    mova1f 0
;; Take over the IO pins
    movl 0b00001101
    mova SFR_SYS_CFG
    ;;  Set it to output
    mova1f 3

blink_loop:
    ;;  Set LEDs high
    mova2f 3
    call delay_loop
    ;;  Set LEDs low
    mova2f 0
    call delay_loop

    jmp blink_loop
wait_for_reception:
;    Per default our comparator is high. Let's wait for it to become low ⇒ indicates host transmission
    waitb WB_PORT_I0_FALL
;    Perhaps this still remembered a falling edge, so check if it's low now
    btsc SFR_PORT_IO, 0
;    If it was still 1, this will be executed
    jmp wait_for_reception
;    Otherwise, let's continue here
;    //
;    TODO


send_data:

delay_loop:
    movl 0xFF
    mova SFR_DATA_REG0
a:
    movl 0xFF
    mova SFR_DATA_REG1
b:
    movl 0xFF
    mova SFR_DATA_REG2
c:
    decsz SFR_DATA_REG2, f
    jmp c

    decsz SFR_DATA_REG1, f
    jmp b

    decsz SFR_DATA_REG0, f
    jmp a


    ret
