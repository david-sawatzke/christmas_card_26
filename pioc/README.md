Use with [customasm](https://github.com/hlorenzi/customasm)

# Note on the PIOC
- The pioc can perform suprisingly complex encoding/decoding timing wise, which is very useful for us. Unfortunately, it can only do so on one pin, and that is the pin 0 (not pin 1 at all)
- It can also only do the IO level, not direction, so useless for us in TX anyways?
⇒ Use it for RX only
- Use bitbanging for the output?
  - Idea: Use a host timer output for it, toggle it by taking over from the host?
- ~~Use timer 1 for tx~~:
  - Just let it count and wait on it? ⇒ Can't wait on the output
  - Can't even check any kind of overflow bit? WTF?
  - ⇒ Pretty useless?
