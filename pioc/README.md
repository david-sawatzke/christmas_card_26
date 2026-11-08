# PIOC Firmware for emulation

ISO 14443-3A / NFC Forum Type 2 Tag emulation (106 kbps Modified Miller RX, 847.5 kHz Manchester load-modulated TX) running on the PIOC.

Mostly LLM coded, works, but needs a cleanup pass

## Custom assembly

Using `customasm` & the definitions `CHRISC8B.asm`/`pioc_ruleset.asm`

## Pins

- `IO0` (`PC18`): RX envelope input (comparator output)
- `IO1` (`PC19`): Load modulation & comparator input

To save pins, IO1 is used as the `SIG` pin (so it can be shared with the comparator input), this unfortunately means that the modulation is more complex (as the advandaced timer features aren't available)

## PIOC SRAM Map

- 0x0000: PIOC firmware
- 0x0800: Type 2 tag blocks 0..31 (128 bytes)
- 0x0880: 12-byte zero pad for 16-byte `READ` bursts on blocks `29..31`
- 0x08A0: Host-precomputed `READ(0..31)` CRC-16 table `[CRC_LO, CRC_HI]`
- 0x08E0: Prebuilt `ATQA`, `CL1_ANTI`, `CL1_SAK`, `CL2_ANTI`, `CL2_SAK` reply frames

## Host–PIOC Interface

- Most Host ⇒ PIOC communication (the NFC data) happens over the SRAM (requires halting the pioc)
- `WRITE` mailbox: On a valid 8-byte `WRITE` (`0xA2`), the PIOC updates `DATA_REG17` (block) and `DATA_REG18..21` (4 payload bytes), and sets `SB_INT_REQ`. 
  - The host ISR should pause the PIOC, commit user blocks `4..31`, update affected `READ` CRCs, resume the core, and clear the IRQ.
  - Or not, the host could also perform other tasks
- Diagnostics:
    - `DATA_REG27:DATA_REG26` store the calibrated bit period `436 + bit_int + bit_frac/256` cy
    - `DATA_REG15` stores the last Start-of-Communication pause `W_meas` (ticks)
    - `DATA_REG28..31` count `boot`, `atqa`, `rx_done`, and `last_cmd`
    - `SFR_STATUS_REG` bits `4` and `5` expose coarse (`SB_GP_BIT_X`) and fine (`SB_GP_BIT_Y`) FLL lock.
