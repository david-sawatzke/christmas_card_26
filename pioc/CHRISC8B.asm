;;  Bank definition
#bankdef rom {
    #bits 16
    #addr 0x0000
    #size 0x0800  ; 2K instructions capacity for the eMCU program ROM (0x0000 to 0x07FF)
    #outp 0
}

; Helper subrule to handle destination selections (d = A/0 or F/1/empty)
; Bit 12 of the instruction word determines the target register destination
#subruledef dest {
    a => 0`1
    f => 1`1
}

#ruledef wch_risc8b {
    ; =========================================================================
    ; CONTROL CLASS (18 instructions)
    ; =========================================================================
    nop                 => 0x00 @ 0x00
    clrwdt              => 0x08 @ 0x00
    sleep               => 0x0C @ 0x00
    sleepx {k: u2}      => 0b000011 @ k @ 0x00
    waitb {b: u3}       => 0b00010 @ b @ 0x00
    waitrd              => 0x10 @ 0x00
    waitwr              => 0x14 @ 0x00
    rdcode              => 0x18 @ 0x00
    rcode {k: u2}       => 0x0018 | k
    wrcode              => 0x1C @ 0x00
    exec {k: u2}        => 0x001C | k
    pushas              => 0x20 @ 0x00
    popas               => 0x24 @ 0x00
    pusha2              => 0x28 @ 0x00
    popa2               => 0x2C @ 0x00
    ret                 => 0x30 @ 0x00
    retz                => 0x34 @ 0x00
    retie               => 0x38 @ 0x00

    ; =========================================================================
    ; BYTE-ORIENTED OPERATION CLASS (16 instructions)
    ; =========================================================================
    clra                => 0x04 @ 0x00
    clr {f: u8}         => f @ 0x01

    ; Extended 9-bit address destinations (0x000 - 0x1FF)
    mova {F: u9}             => F[7:0] @ 0b0001000 @ F[8:8]
    mov {F: u9}, {d: dest}   => F[7:0] @ 0`3 @ d @ 1`3 @ F[8:8]
    mov {F: u9}              => F[7:0] @ 0b0001001 @ F[8:8] ; Default d=1

    ; Standard 8-bit operations with destination flexibility
    inc {f: u8}, {d: dest}   => f @ 0`3 @ d[0:0] @ 4`4
    inc {f: u8}              => f @ 0x14

    dec {f: u8}, {d: dest}   => f @ 0`3 @ d @ 5`4
    dec {f: u8}              => f @ 0x15

    incsz {f: u8}, {d: dest} => f @ 0`3 @ d @ 6`4
    incsz {f: u8}            => f @ 0x16

    decsz {f: u8}, {d: dest} => f @ 0`3 @ d @ 7`4
    decsz {f: u8}            => f @ 0x17

    swap {f: u8}, {d: dest}  => f @ 0`3 @ d @ 8`4
    swap {f: u8}             => f @ 0x18

    and {f: u8}, {d: dest}   => f @ 0`3 @ d @ 9`4
    and {f: u8}              => f @ 0x19

    ior {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xA`4
    ior {f: u8}              => f @ 0x1A

    xor {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xB`4
    xor {f: u8}              => f @ 0x1B

    add {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xC`4
    add {f: u8}              => f @ 0x1C

    sub {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xD`4
    sub {f: u8}              => f @ 0x1D

    rcl {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xE`4
    rcl {f: u8}              => f @ 0x1E

    rcr {f: u8}, {d: dest}   => f @ 0`3 @ d @ 0xF`4
    rcr {f: u8}              => f @ 0x1F

    ; =========================================================================
    ; CONSTANT CLASS (16 instructions)
    ; =========================================================================
    retl {k: u8}        => k @ 0x20
    retln {k: u8}       => k @ 0x21
    movip {k: u9}       => k[7:0] @ 0b0010001 @ k[8:8]
    movia {k: u10}      => k[7:0] @ 0b001001 @ k[9:8]
    mova1f {k: u8}      => k @ 0x23
    mova2f {k: u8}      => k @ 0x25
    mova2p {k: u8}      => k @ 0x26
    mova1p {k: u8}      => k @ 0x27
    movl {k: u8}        => k @ 0x28
    andl {k: u8}        => k @ 0x29
    iorl {k: u8}        => k @ 0x2A
    xorl {k: u8}        => k @ 0x2B
    addl {k: u8}        => k @ 0x2C
    subl {k: u8}        => k @ 0x2D
    cmpln {k: u8}       => k @ 0x2E
    cmpl {k: u8}        => k @ 0x2F

    ; =========================================================================
    ; BIT-ORIENTED OPERATION CLASS (9 instructions)
    ; =========================================================================
    bc {f: u8}, {b: u3}   => f @ 0b01000 @ b
    bs {f: u8}, {b: u3}   => f @ 0b01001 @ b
    btsc {f: u8}, {b: u3} => f @ 0b01010 @ b
    btss {f: u8}, {b: u3} => f @ 0b01011 @ b

    bctc {a: u2}          => 0b000111 @ a @ 0x00
    bp1f {a: u2}, {b: u3} => 0b100 @ a @ b @ 0x00
    bp2f {a: u2}, {b: u3} => 0b101 @ a @ b @ 0x00
    bg1f {a: u2}, {b: u3} => 0b110 @ a @ b @ 0x00
    bg2f {a: u2}, {b: u3} => 0b111 @ a @ b @ 0x00

    ; =========================================================================
    ; TRANSFER CLASS (7 instructions)
    ; =========================================================================
    jmp {k: u12}          => k[7:0] @ 0b0110 @ k[11:8]
    call {k: u12}         => k[7:0] @ 0b0111 @ k[11:8]
    jnz {k: u10}          => k[7:0] @ 0b001100 @ k[9:8]
    jz  {k: u10}          => k[7:0] @ 0b001101 @ k[9:8]
    jnc {k: u10}          => k[7:0] @ 0b001110 @ k[9:8]
    jc  {k: u10}          => k[7:0] @ 0b001111 @ k[9:8]
    cmpz {K: u7}, {k: u8} => k @ 0b1 @ K

    ; =========================================================================
    ; HELPERS
    ; =========================================================================
    dw {value: u16}  => value[7:0] @ value[15:8]
    db {value: u8}  => value
}
