#include "pioc_ruleset.asm"
    dw 0x0000
    jmp main_init
    dw 0x0FFF

main_init:
    ; 1. Initialize the 16-bit pointer to the start of the string
    MOVL hello_str[7:0]
    MOVA SFR_DATA_REG1       ; Pointer Low Byte
    MOVL hello_str[15:8]
    MOVA SFR_DATA_REG2       ; Pointer High Byte

char_loop:
    ; 2. Prepare the address for the ROM read instruction
    MOV SFR_DATA_REG1, 0     ; Move pointer low byte into A register
    MOVA SFR_INDIR_ADDR      ; SFR_INDIR_ADDR = A
    MOV SFR_DATA_REG2, 0     ; Move pointer high byte into A register

    ; 3. Read the 16-bit word from the program ROM
    RDCODE                   ; Low byte goes to A, High byte to SFR_INDIR_ADDR

    ; 4. Check for the null terminator (0) to see if string is done
    ANDL 0xFF                ; Updates Z flag based on A register content
    JZ main_init             ; If Z=1 (character is 0), reset pointer to start over

    ; 5. Stream the byte out to Data Register 0
    MOVA SFR_DATA_REG0       ; Write the character from A into data register 0

    ; 6. Increment the 16-bit pointer (SFR_DATA_REG2:SFR_DATA_REG1)
    INCSZ SFR_DATA_REG1, 1   ; Increment low byte. Skip next instruction if it rolls over to 0.
    JMP char_loop            ; No rollover: jump straight back to process next character
    INCSZ SFR_DATA_REG2, 1   ; Rollover occurred: increment high byte
    JMP char_loop            ; Repeat loop

hello_str:
    ; Storing string characters as words (low byte holds the ASCII character)
    dw "H"
    dw "e"
    dw "l"
    dw "l"
    dw "o"
    dw " "
    dw "W"
    dw "o"
    dw "r"
    dw "l"
    dw "d"
    dw 0                     ; Null-terminator mark
