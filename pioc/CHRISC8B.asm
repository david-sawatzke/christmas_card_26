#bankdef rom {
    #bits 16
    #addr 0x0000
    #size 0x0800  ; 2K instructions capacity for the eMCU program ROM (0x0000 to 0x07FF)
    #outp 0
}

; Helper subrule to handle destination selections (d = A/0 or F/1/empty)
; Bit 12 of the instruction word determines the target register destination
#subruledef dest {
    A => 0
    a => 0
    0 => 0
    F => 1
    f => 1
    1 => 1
}

#ruledef wch_risc8b {
    ; =========================================================================
    ; CONTROL CLASS (18 instructions & aliases)
    ; =========================================================================
    nop                 => 0x00 @ 0x00
    clrwdt              => 0x08 @ 0x00
    wdt                 => 0x08 @ 0x00
    sleep               => 0x0c @ 0x00
    halt                => 0x0c @ 0x00
    sleepx {k: u2}      => (0x0c | k) @ 0x00
    waitb {b: u3}       => (0x10 | b) @ 0x00
    waitrd              => 0x10 @ 0x00
    waitwr              => 0x14 @ 0x00
    waitspi             => 0x14 @ 0x00
    rdcode              => 0x18 @ 0x00
    rcode {k: u2}       => (0x18 | k) @ 0x00
    wrcode              => 0x1c @ 0x00
    exec {k: u2}        => (0x1c | k) @ 0x00
    pushas              => 0x20 @ 0x00
    push                => 0x20 @ 0x00
    popas               => 0x24 @ 0x00
    pop                 => 0x24 @ 0x00
    pusha2              => 0x28 @ 0x00
    popa2               => 0x2c @ 0x00
    ret                 => 0x30 @ 0x00
    return              => 0x30 @ 0x00
    retz                => 0x34 @ 0x00
    retok               => 0x34 @ 0x00
    retie               => 0x38 @ 0x00
    reti                => 0x38 @ 0x00

    ; =========================================================================
    ; BYTE-ORIENTED OPERATION CLASS (16 instructions & aliases)
    ; =========================================================================
    clra                => 0x04 @ 0x00
    clr {f: u8}         => f @ 0x01
    clrf {f: u8}        => f @ 0x01

    ; Extended 9-bit address destinations (0x000 - 0x1FF)
    mova {F: u9}        => (F & 0xff)[7:0] @ (0x10 | ((F >> 8) & 1))[7:0]
    mov {F: u9}, a      => (F & 0xff)[7:0] @ (0x02 | ((F >> 8) & 1))[7:0]
    mov {F: u9}, 0      => (F & 0xff)[7:0] @ (0x02 | ((F >> 8) & 1))[7:0]
    mov {F: u9}, f      => (F & 0xff)[7:0] @ (0x12 | ((F >> 8) & 1))[7:0]
    mov {F: u9}, 1      => (F & 0xff)[7:0] @ (0x12 | ((F >> 8) & 1))[7:0]
    mov {F: u9}         => (F & 0xff)[7:0] @ (0x12 | ((F >> 8) & 1))[7:0]

    ; Standard 8-bit operations with destination flexibility
    inc {f: u8}, {d: dest}   => f @ (0x04 | (d << 4))
    inc {f: u8}              => f @ 0x14
    incf {f: u8}, {d: dest}  => f @ (0x04 | (d << 4))
    incf {f: u8}             => f @ 0x14

    dec {f: u8}, {d: dest}   => f @ (0x05 | (d << 4))
    dec {f: u8}              => f @ 0x15
    decf {f: u8}, {d: dest}  => f @ (0x05 | (d << 4))
    decf {f: u8}             => f @ 0x15

    incsz {f: u8}, {d: dest} => f @ (0x06 | (d << 4))[7:0]
    incsz {f: u8}            => f @ 0x16
    incfsz {f: u8}, {d: dest}=> f @ (0x06 | (d << 4))
    incfsz {f: u8}           => f @ 0x16

    decsz {f: u8}, {d: dest} => f @ (0x07 | (d << 4))
    decsz {f: u8}            => f @ 0x17
    decfsz {f: u8}, {d: dest}=> f @ (0x07 | (d << 4))
    decfsz {f: u8}           => f @ 0x17

    swap {f: u8}, {d: dest}  => f @ (0x08 | (d << 4))
    swap {f: u8}             => f @ 0x18
    swapf {f: u8}, {d: dest} => f @ (0x08 | (d << 4))
    swapf {f: u8}            => f @ 0x18

    and {f: u8}, {d: dest}   => f @ (0x09 | (d << 4))
    and {f: u8}              => f @ 0x19
    andf {f: u8}, {d: dest}  => f @ (0x09 | (d << 4))
    andf {f: u8}             => f @ 0x19

    ior {f: u8}, {d: dest}   => f @ (0x0a | (d << 4))
    ior {f: u8}              => f @ 0x1a
    iorf {f: u8}, {d: dest}  => f @ (0x0a | (d << 4))
    iorf {f: u8}             => f @ 0x1a

    xor {f: u8}, {d: dest}   => f @ (0x0b | (d << 4))
    xor {f: u8}              => f @ 0x1b
    xorf {f: u8}, {d: dest}  => f @ (0x0b | (d << 4))
    xorf {f: u8}             => f @ 0x1b

    add {f: u8}, {d: dest}   => f @ (0x0c | (d << 4))
    add {f: u8}              => f @ 0x1c
    addf {f: u8}, {d: dest}  => f @ (0x0c | (d << 4))
    addf {f: u8}             => f @ 0x1c

    sub {f: u8}, {d: dest}   => f @ (0x0d | (d << 4))
    sub {f: u8}              => f @ 0x1d
    subf {f: u8}, {d: dest}  => f @ (0x0d | (d << 4))
    subf {f: u8}             => f @ 0x1d

    rcl {f: u8}, {d: dest}   => f @ (0x0e | (d << 4))
    rcl {f: u8}              => f @ 0x1e
    rclf {f: u8}, {d: dest}  => f @ (0x0e | (d << 4))
    rclf {f: u8}             => f @ 0x1e
    rlf {f: u8}, {d: dest}   => f @ (0x0e | (d << 4))
    rlf {f: u8}              => f @ 0x1e

    rcr {f: u8}, {d: dest}   => f @ (0x0f | (d << 4))
    rcr {f: u8}              => f @ 0x1f
    rcrf {f: u8}, {d: dest}  => f @ (0x0f | (d << 4))
    rcrf {f: u8}             => f @ 0x1f
    rrf {f: u8}, {d: dest}   => f @ (0x0f | (d << 4))
    rrf {f: u8}              => f @ 0x1f

    ; =========================================================================
    ; CONSTANT CLASS (16 instructions)
    ; =========================================================================
    retl {k: u8}        => k @ 0x20
    retln {k: u8}       => k @ 0x21
    reter {k: u8}       => k @ 0x21
    movip {k: u9}       => (k & 0xff) @ (0x22 | ((k >> 8) & 1))
    movia {k: u10}      => (k & 0xff) @ (0x24 | ((k >> 8) & 3))
    movaif {k: u8}      => k @ 0x23
    mova2f {k: u8}      => k @ 0x25
    mova2p {k: u8}      => k @ 0x26
    movaip {k: u8}      => k @ 0x27
    mova ip {k: u8}     => k @ 0x27
    movl {k: u8}        => k @ 0x28
    andl {k: u8}        => k @ 0x29
    iorl {k: u8}        => k @ 0x2a
    xorl {k: u8}        => k @ 0x2b
    addl {k: u8}        => k @ 0x2c
    subl {k: u8}        => k @ 0x2d
    cmpln {k: u8}       => k @ 0x2e
    cmpl {k: u8}        => k @ 0x2f

    ; =========================================================================
    ; BIT-ORIENTED OPERATION CLASS (9 instructions)
    ; =========================================================================
    bc {f: u8}, {b: u3}   => f @ (0x40 | b)
    bcf {f: u8}, {b: u3}  => f @ (0x40 | b)
    bs {f: u8}, {b: u3}   => f @ (0x48 | b)
    bsf {f: u8}, {b: u3}  => f @ (0x48 | b)
    btsc {f: u8}, {b: u3} => f @ (0x50 | b)
    btfsc {f: u8}, {b: u3}=> f @ (0x50 | b)
    btss {f: u8}, {b: u3} => f @ (0x58 | b)
    btfss {f: u8}, {b: u3}=> f @ (0x58 | b)

    bctc {a: u2}        => (0x1c | a) @ 0x00
    bp1f {a: u2}, {b: u3} => (0x80 | (a << 3) | b) @ 0x00
    bp2f {a: u2}, {b: u3} => (0xa0 | (a << 3) | b) @ 0x00
    bg1f {a: u2}, {b: u3} => (0xc0 | (a << 3) | b) @ 0x00
    bg2f {a: u2}, {b: u3} => (0xe0 | (a << 3) | b) @ 0x00

    ; =========================================================================
    ; TRANSFER CLASS (7 instructions)
    ; =========================================================================
    jmp {k: u12}        => k[7:0] @  0x6 @ k[11:8]
    goto {k: u12}       => k[7:0] @  0x6 @ k[11:8]
    call {k: u12}       => k[7:0] @  0x7 @ k[11:8]
    jnz {k: u12}        => k[7:0] @  0x3 @ (0x0 | k[9:8])[3:0]
    jz  {k: u12}        => k[7:0] @  0x3 @ (0x4 | k[9:8])[3:0]
    jnc {k: u12}        => k[7:0] @  0x3 @ (0x8 | k[9:8])[3:0]
    jc  {k: u12}        => k[7:0] @  0x3 @ (0xC | k[9:8])[3:0]
    cmpz {K: u7}, {k: u8} => k @ (0x80 | K)[7:0]

    ; Helpers
    dw {value} => value[7:0] @ value[15:8]
    db {value: u8} => value[7:0]
}
