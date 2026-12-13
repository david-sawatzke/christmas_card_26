#!/usr/bin/env python3
"""Interactive terminal mockup of the 2026 card UI: menu + PSU (PD lab supply) mode.

Renders the real display topology: a 9x9 warm-white LED matrix (the "canvas")
plus the two snowman eyes on a row above it (columns 1 and 7). The firmware font
is parsed from src/util/text/font.rs, scrolling uses the firmware's 75 ms/column
timing, and the gamma curve is approximated as v^2.2.

Simulated hardware: PD source profiles (PPS charger / fixed-only / dumb 5V /
mixed fixed+PPS — the mixed one has a 20V fixed island beyond its PPS range),
the ETA7014's 35 mOhm sag, and a switchable resistive load (which the PPS
contract current-limits -> CC mode with droop becomes visible on the readout).

Keys:  <- / ->  L / R (hold to auto-repeat)      Space  Select      Enter  Start
       p  cycle PD source profile               o  cycle load     q  quit

Run:   python3 mockups/psu_ui.py        (needs a truecolor terminal)
       python3 mockups/psu_ui.py --selftest   (headless scripted run)
"""

import re
import sys
import time
import random
from pathlib import Path

# --- display constants (mirror firmware) ---
WIDTH = HEIGHT = 9
EYE_COLS = (1, 7)          # physical eye positions above the canvas
TEXT_MS = 75                # util::text::TEXT_DURATION
SPLASH_MS = 2000            # polarity splash on PSU entry
NEGOTIATE_MS = 300           # simulated PD round trip
CUE_MS = 350                # eyes flash when a contract collapse kills the output
PPS_KEEPALIVE_S = 10         # SinkPPSPeriodic re-request interval
BRIGHT = 230
MID = 90
DIM = 36
GAMMA = 2.2
LED_RGB = (255, 197, 143)   # XL-1608WWC warm white
I_LOG_STEPS = [2, 5, 10, 20, 50, 100, 200, 500, 1000]  # mA thresholds, 9 px bar


# --- firmware font -----------------------------------------------------------
def load_font():
    """Parse LETTERS from font.rs; key = firmware index (c - b' ')."""
    path = Path(__file__).resolve().parent.parent / "src/util/text/font.rs"
    src = path.read_text()
    letters = []
    for m in re.finditer(r"Letter\(\[([^\]]*)\]\)", src):
        body = m.group(1).replace("Letter::END_MARKER", "0x80")
        cols = [int(t, 0) for t in re.findall(r"(?:0b[01]+|0x[0-9a-fA-F]+)", body)]
        letters.append(cols)
    letters = letters[:100]
    if len(letters) != 100:
        raise SystemExit(f"font.rs: expected 100 letters, got {len(letters)}")
    return {i: cols for i, cols in enumerate(letters)}


FONT = load_font()


def letter_cols(char):
    """Columns of a char per firmware Letter::get/downshift semantics."""
    idx = char - 32 if 32 <= char < 32 + 100 else None
    cols = FONT.get(idx)
    if cols is None:
        cols = FONT[ord("P") - 32]  # LETTER_UNKNOWN-ish fallback box
    out = []
    for c in cols:
        if c == 0x80:
            break
        out.append((2 * (c >> 7), c & 0x7F))
    return out


# --- 3x4 digits ---------------------------
# Each glyph is literal pixel art, rows top -> bottom:
#   '#' = bright, '.' = dim hint (completes the 7-seg silhouette of 3/6/8/9),
#   ' ' = off.
NANO = {
    '0': (" ##",
          " ..",
          " ..",
          " ##"),
    '1': ("  #",
          "  #",
          "  #",
          "  #"),
    '2': (" ##",
          "  #",
          " # ",
          " ##"),
    '3': (" ##",
          "  #",
          " .#",
          " ##"),
    '4': (" # ",
          " ##",
          "  #",
          "  #"),
    '5': (" ##",
          " # ",
          "  #",
          " ##"),
    '6': (" #.",
          " # ",
          " ##",
          " ##"),
    '7': (" ##",
          "  #",
          "  #",
          "  #"),
    '8': (" ##",
          "##.",
          ".##",
          "## "),
    '9': (" ##",
          " ##",
          "  #",
          " .#"),
    '-': ("   ",
          "   ",
          "###",
          "   "),
}

# PSU entry splash, in two parts shown for SPLASH_MS each:
#   1. pinout hint (+ outer/top, - inner/bottom)
#   2. value scales (V digits are dV, A digits are cA)
# Any button skips the whole splash.
SPLASH_PINOUT = (
    "   ### ##",
    "  ###   #",
    "  #### ##",
    "   ######",
    "         ",
    "######   ",
    "#######  ",
    "#    ##  ",
    "######   ",
)
SPLASH_SCALE = (
    "  # #  # ",
    " ## #  # ",
    "# # #  # ",
    " ##  ##  ",
    "         ",
    "     ##  ",
    " ## #  # ",
    "#   #### ",
    " ## #  # ",
)
SPLASHES = (SPLASH_PINOUT, SPLASH_SCALE)


def blit_art(fb, art, brightness):
    """Render 9-wide ASCII art: '#' = bright, '.' = dim, ' ' = off."""
    for r, row in enumerate(art):
        for c, px in enumerate(row):
            v = brightness if px == "#" else DIM if px == "." else 0
            if v:
                fb[r][c] = v


def blit_nano(fb, x0, y0, text, brightness):
    first_nz = next((i for i, c in enumerate(text) if c != "0"), None)
    for i, ch in enumerate(text):
        b = DIM if first_nz is not None and i < first_nz else brightness
        for r, row in enumerate(NANO[ch]):
            for c, px in enumerate(row):
                v = b if px == "#" else DIM if px == "." else 0
                if v:
                    fb[y0 + r][x0 + i * 3 + c] = v


# --- PD source simulation ----------------------------------------------------
class Pdo:
    def __init__(self, mv=None, lo=None, hi=None, ma=0):
        if mv is not None:
            self.kind, self.mv, self.lo, self.hi, self.ma = "fixed", mv, mv, mv, ma
        else:
            self.kind, self.mv, self.lo, self.hi, self.ma = "pps", None, lo, hi, ma


PROFILES = [
    ("PPS charger", [
        Pdo(mv=5000, ma=3000), Pdo(mv=9000, ma=3000), Pdo(mv=12000, ma=3000),
        Pdo(mv=15000, ma=3000), Pdo(mv=20000, ma=5000),
        Pdo(lo=3300, hi=11000, ma=5000), Pdo(lo=3300, hi=21000, ma=3000)]),
    ("fixed-only charger", [
        Pdo(mv=5000, ma=3000), Pdo(mv=9000, ma=2500),
        Pdo(mv=12000, ma=2000), Pdo(mv=20000, ma=1500)]),
    ("dumb 5V port", None),
    ("mixed fixed+PPS", [
        Pdo(mv=5000, ma=3000), Pdo(mv=9000, ma=3000),
        Pdo(mv=15000, ma=3000), Pdo(mv=20000, ma=5000),
        Pdo(lo=3300, hi=11000, ma=5000), Pdo(lo=3300, hi=16000, ma=3000)]),
]

LEGACY = Pdo(mv=5000, ma=500)


def domain(pdos):
    """Dial domain: PPS ranges merged into continuous segments, uncovered fixed PDOs as islands."""
    if pdos is None:
        return [LEGACY]
    spans = []
    for p in sorted((p for p in pdos if p.kind == "pps"), key=lambda p: (p.lo, p.hi)):
        if spans and p.lo <= spans[-1].hi + 100:
            spans[-1].hi = max(spans[-1].hi, p.hi)
            spans[-1].ma = max(spans[-1].ma, p.ma)
        else:
            spans.append(Pdo(lo=p.lo, hi=p.hi, ma=p.ma))
    islands = [f for f in (p for p in pdos if p.kind == "fixed")
               if not any(s.lo <= f.mv <= s.hi for s in spans)]
    return sorted(spans + islands, key=lambda s: (s.lo, s.hi))


def step(dom, mv, delta):
    """Step mv by delta (100 mV units) within the dial domain."""
    seg = min(dom, key=lambda s: (not (s.lo <= mv <= s.hi), abs((s.lo + s.hi) // 2 - mv)))
    if seg.lo < seg.hi and seg.lo <= mv <= seg.hi:  # continuous segment
        nxt = mv + delta
        if seg.lo <= nxt <= seg.hi:
            return nxt
    pos = dom.index(seg)
    nxt_seg = dom[pos + 1] if delta > 0 and pos + 1 < len(dom) else dom[pos - 1] if delta < 0 and pos > 0 else seg
    if nxt_seg is seg:
        return seg.mv if seg.lo == seg.hi else max(seg.lo, min(seg.hi, mv + delta))
    return nxt_seg.lo if delta > 0 else nxt_seg.hi


def clamp(dom, mv):
    """Snap mv to the nearest available point of the dial domain."""
    for s in dom:
        if s.lo <= mv <= s.hi:
            return mv
    s = min(dom, key=lambda s: min(abs(s.lo - mv), abs(s.hi - mv)))
    return s.mv if s.lo == s.hi else max(s.lo, min(s.hi, mv))


def limit_for(pdos, mv):
    if pdos is None:
        return LEGACY.ma
    best = LEGACY.ma
    for p in pdos:
        if (p.kind == "pps" and p.lo <= mv <= p.hi) or (p.kind == "fixed" and p.mv == mv):
            best = max(best, p.ma)
    return best


# --- scroll machinery (mirrors util::text::scroll) ----------------------------
class Scroller:
    def __init__(self, text, brightness=BRIGHT):
        self.buf = [[0] * WIDTH for _ in range(HEIGHT)]
        self.cols = []  # (downshift, bits) stream over the whole text
        for ch in text:
            for ds, bits in letter_cols(ch):
                self.cols.append((ds, bits))
            self.cols.append(None)  # inter-char blank column
        self.i = 0
        self.brightness = brightness

    def tick(self):
        for row in self.buf:  # move_left
            del row[0]
            row.append(0)
        col = self.cols[self.i] if self.i < len(self.cols) else None
        self.i += 1
        if col is not None:
            ds, bits = col
            v = self.brightness
            for r in range(ds, HEIGHT):
                if bits & 1:
                    self.buf[r][-1] = v
                bits >>= 1

    @property
    def done(self):
        return self.i > len(self.cols) + WIDTH

    def render_into(self, fb):
        for y in range(HEIGHT):
            fb[y] = list(self.buf[y])


# --- app state ----------------------------------------------------------------
MENU = [b" Tetris", b" Snake", b" Pong", b" PSU"]
LOADS = [None, 100.0, 22.0, 8.0, 4.0]  # ohms, None = open


class Ui:
    def __init__(self):
        self.mode = "attract"
        self.menu_idx = 0
        self.scroll = None
        self.snow = [[random.randint(0, 8), random.randint(0, 8)] for _ in range(8)]
        self.page = "setv"
        self.mv = 5000
        self.ma = 500
        self.output = False
        self.splash_part = None
        self.splash_until = 0.0
        self.pend = None            # pending (mv, ma) with deadline
        self.contract = (5000, 3000, "fixed")
        self.active = None          # contracted PPS APDO (None = fixed/legacy)
        self.cue_until = 0.0        # one-shot eyes flash after a contract collapse
        self.keepalive = 0.0
        self.src = 0
        self.load = 0
        self.blink = None          # field ("v"/"a") flashing after a refused change
        self.blink_until = 0.0
        self.last_scroll_t = 0.0
        self.last_lr = {}
        self.combo_since = None
        self.blink_open = True
        self.blink_until = time.monotonic() + random.uniform(2, 8)
        self.debounce = {}

    # -- helpers --
    def pdos(self):
        return PROFILES[self.src][1]

    def dom(self):
        return domain(self.pdos())

    def negotiate(self, mv, ma, now):
        if (mv, ma) != (self.contract[0], self.contract[1]) or self.pend:
            self.pend = (mv, ma, now + NEGOTIATE_MS / 1000)

    def settle(self, now):
        if self.pend and now >= self.pend[2]:
            mv, ma, _ = self.pend
            self.pend = None
            pps = [p for p in (self.pdos() or []) if p.kind == "pps" and p.lo <= mv <= p.hi]
            if pps:
                # a live output stays on its contracted APDO: a different object
                # position is a real power transition. Off: re-pick the best.
                if not (self.output and self.active and self.active.lo <= mv <= self.active.hi):
                    self.active = max(pps, key=lambda p: (p.ma, p.hi))
                self.contract = (mv, min(ma, self.active.ma), "pps")  # our limit is granted
                self.keepalive = now + PPS_KEEPALIVE_S
            else:
                # fixed/legacy: the source grants its own maximum; the
                # operating current we sent is informational
                self.active = None
                self.contract = (mv, limit_for(self.pdos(), mv), "fixed")
                self.keepalive = 0

    def pps_span(self, mv):
        """The continuous PPS range containing mv, or None (fixed island / legacy)."""
        return next((s for s in self.dom() if s.lo < s.hi and s.lo <= mv <= s.hi), None)

    def same_apdo(self, a, b):
        """Both points inside the contracted APDO = same-object re-request.
        Object changes are real transitions (VBUS dips) -> refused while on."""
        return (self.active is not None
                and self.active.lo <= min(a, b) and max(a, b) <= self.active.hi)

    def block_blink(self, field, now):
        """Refuse feedback: flash the field twice."""
        self.blink = field
        self.blink_until = now + 4 * 0.15

    def blink_hides(self, field, now):
        if self.blink != field:
            return False
        t = (self.blink_until - now) / 0.15
        return 0 <= t < 4 and int(t) % 2 == 1

    def limit_digits(self):
        """A field on set pages: our PPS limit, the source's fixed value, or dashes."""
        if self.pdos() is None:
            return "---"
        if self.pps_span(self.mv) is None:
            return f"{limit_for(self.pdos(), self.mv) // 10:03d}"
        return f"{self.ma // 10:03d}"

    def measurements(self):
        """(terminal voltage mV, current mA) as the pads see it."""
        if not self.output:
            return 0, 0
        mv, lim, _ = self.contract
        r = LOADS[self.load]
        if r is None:
            return mv, 0
        i0 = mv / r  # mA (mV / ohm)
        if i0 > lim:  # source CC limit reached -> droop
            i = lim
            return int(i * r), int(i)  # terminal voltage collapses to I*R (mV)
        i = i0
        return int(mv - 0.035 * i), int(i)

    # -- input --
    def key(self, k, now):
        if k == "load":  # simulator: cycle the test load
            self.load = (self.load + 1) % len(LOADS)
            return
        if k == "src":  # simulator: source hard reset / alive contract collapse
            # (a physical replug cuts VBUS = the CPU's own supply: that case is
            #  a plain reboot, not an event this firmware would ever see)
            self.src = (self.src + 1) % len(PROFILES)
            if self.output:
                self.cue_until = now + CUE_MS / 1000  # "it died", not "you turned it off"
            self.output = False  # contract collapsed
            self.active = None
            self.contract = (5000, 3000, "fixed")
            self.pend = None
            if self.mode == "psu":
                self.mv = clamp(self.dom(), self.mv)
                self.ma = min(self.ma, limit_for(self.pdos(), self.mv))
                self.negotiate(self.mv, self.ma, now)
            return
        if self.mode == "attract":
            if k == "start":
                self.mode = "menu"
                self.scroll = Scroller(MENU[self.menu_idx])
            return
        if self.mode == "psu" and self.splash_part is not None:
            self.splash_part = None  # any button skips the splash
            return
        if self.mode == "menu":
            if k == "select":
                self.menu_idx = (self.menu_idx + 1) % len(MENU)
                self.scroll = Scroller(MENU[self.menu_idx])
            elif k == "r":
                self.menu_idx = (self.menu_idx - 1) % len(MENU)
                self.scroll = Scroller(MENU[self.menu_idx])
            elif k == "l":
                self.mode = "attract"
            elif k == "start":
                if self.menu_idx == 3:
                    self.mode = "psu"
                    self.page = "setv"
                    self.splash_part = 0
                    self.splash_until = now + SPLASH_MS / 1000
                    self.mv = clamp(self.dom(), 5000)
                    self.ma = 500
                    self.output = False
                    self.negotiate(self.mv, self.ma, now)
                else:  # game entry: stub in the mockup
                    self.scroll = Scroller(b" only PSU here :)")
        elif k == "start":
            if self.output:
                self.output = False
            elif not self.pend:  # not while renegotiating
                self.output = True
        elif k == "select":
            self.page = {"setv": "seti", "seti": "read", "read": "setv"}[self.page]
        elif k in ("l", "r"):
            self.last_lr[k] = now
            both = all(now - self.last_lr.get(b, -9) < 0.35 for b in ("l", "r"))
            if both:
                if self.combo_since is None:
                    self.combo_since = now
                elif now - self.combo_since >= 0.5:
                    self.combo_since = None
                    self.output = False  # L+R held together: leave PSU
                    self.mode = "menu"
                    self.scroll = Scroller(MENU[self.menu_idx])
                    return
            else:
                self.combo_since = None
            if self.page in ("setv", "read"):  # voltage nudges, also while monitoring
                target = step(self.dom(), self.mv, -100 if k == "l" else 100)
                # live output may only move within the contracted APDO; crossing
                # onto another object (or a fixed island) is a real transition
                # (VBUS dips) -> refuse while the output is on
                if self.output and not self.same_apdo(self.mv, target):
                    self.block_blink("v", now)
                elif target != self.mv:
                    self.mv = target
                    lim = self.active.ma if self.output else limit_for(self.pdos(), self.mv)
                    self.ma = min(self.ma, lim)
                    self.negotiate(self.mv, self.ma, now)
            elif self.page == "seti":
                # on fixed contracts the operating current is informational and
                # on a legacy port there is none at all -> refuse to change it
                if self.pps_span(self.mv) is None:
                    self.block_blink("a", now)
                else:
                    # live: capped at the contracted object's limit
                    lim = self.active.ma if self.output else limit_for(self.pdos(), self.mv)
                    self.ma = max(min(lim, 100), min(lim, self.ma + (-100 if k == "l" else 100)))
                    self.negotiate(self.mv, self.ma, now)

    # -- periodic --
    def tick(self, now):
        if self.blink is not None and now >= self.blink_until:
            self.blink = None
        if self.splash_part is not None and now >= self.splash_until:
            if self.splash_part == 0:  # advance to part 2
                self.splash_part = 1
                self.splash_until = now + SPLASH_MS / 1000
            else:
                self.splash_part = None  # splash over
        if self.pend is None and self.keepalive and now >= self.keepalive:
            self.keepalive = now + PPS_KEEPALIVE_S  # PPS keepalive fired
        if now - self.last_scroll_t >= TEXT_MS / 1000:  # text::scroll ticker
            self.last_scroll_t = now
            if self.scroll is not None:
                self.scroll.tick()
        if self.mode == "menu" and self.scroll is not None and self.scroll.done:
            self.scroll = Scroller(MENU[self.menu_idx])  # loop the name
        if self.mode == "attract":
            for f in self.snow:
                f[1] = (f[1] + 1) % HEIGHT
                if f[1] == 0:
                    f[0] = random.randint(0, 8)
        # eye blink (outside PSU output indication)
        if now >= self.blink_until:
            if self.blink_open:
                self.blink_open = False
                self.blink_until = now + random.uniform(0.08, 0.15)
            else:
                self.blink_open = True
                self.blink_until = now + random.uniform(2, 8)
        self.settle(now)

    # -- drawing --
    def draw(self, now):
        fb = [[0] * WIDTH for _ in range(HEIGHT)]
        eyes = [0, 0]

        if self.mode == "attract":
            for x, y in self.snow:
                fb[y][x] = MID
            eyes = [BRIGHT if self.blink_open else 0] * 2
        elif self.mode == "menu":
            if self.scroll:
                self.scroll.render_into(fb)
            eyes = [BRIGHT if self.blink_open else 0] * 2
        elif self.mode == "psu":
            if self.splash_part is not None:
                self.draw_splash(fb)
            elif self.page == "read":
                self.draw_read(fb, now)
            else:
                self.draw_set(fb, now)
            if self.output:
                # on = lit, off = dark; the glow rises with the load current
                _, ma = self.measurements()
                lvl = sum(1 for t in I_LOG_STEPS if ma >= t)
                glow = 100 + lvl * (255 - 100) // 9
                eyes = [glow, glow]
            elif now < self.cue_until:
                eyes = [BRIGHT, BRIGHT]  # one-shot: the contract died under us
        return fb, eyes

    def draw_splash(self, fb):
        blit_art(fb, SPLASHES[self.splash_part], BRIGHT)

    def dual(self, fb, now, vdig, adig, vb, ab):
        """Both values at once: V digits rows 0-3, empty row 4, A digits rows 5-8.
        Fixed point is implied: V = digits/10, A = digits/100."""
        if not self.blink_hides("v", now):
            blit_nano(fb, 0, 0, vdig, vb)
        if not self.blink_hides("a", now):
            blit_nano(fb, 0, 5, adig, ab)

    def draw_set(self, fb, now):
        self.dual(fb, now, f"{self.mv // 100:03d}", self.limit_digits(),
                  BRIGHT if self.page == "setv" else MID,
                  BRIGHT if self.page == "seti" else MID)

    def draw_read(self, fb, now):
        mv, ma = self.measurements()
        self.dual(fb, now, f"{mv // 100:03d}", f"{ma // 10:03d}", BRIGHT, BRIGHT)


# --- rendering ----------------------------------------------------------------
# Character cells are ~1:2 (w:h), so SCALE_X = 2 * SCALE_Y makes square pixels
SCALE_X = 4  # character cells per pixel, horizontally
SCALE_Y = 2  # character cells per pixel, vertically


def bg_color(v):
    f = (v / 255) ** GAMMA
    if v:
        f = max(f, 0.08)  # dim values (hints!) must stay visible on terminal black
    r, g, b = (int(c * f) for c in LED_RGB)
    return f"\x1b[48;2;{r};{g};{b}m"


def frame(fb, eyes, status):
    rows = [[0] * WIDTH]            # eye row
    for c in EYE_COLS:
        rows[0][c] = eyes[0 if c == EYE_COLS[0] else 1]
    rows.append([0] * WIDTH)        # gap to the matrix
    rows += fb
    out = []
    for px in rows:
        line = "".join(f"{bg_color(v)}{' ' * SCALE_X}" for v in px) + "\x1b[0m"
        out += [line] * SCALE_Y
    out.append("")
    out += status
    return "\x1b[H" + "\x1b[J\n".join(out)


def status_lines(ui, now):
    mv, ma = ui.measurements()
    prof = PROFILES[ui.src][0]
    pend = f" -> requesting {ui.pend[0]} mV/{ui.pend[1]} mA" if ui.pend else ""
    ka = f"  keepalive in {ui.keepalive - now:4.1f}s" if ui.keepalive and not ui.pend else ""
    load = "open" if LOADS[ui.load] is None else f"{LOADS[ui.load]:g} \u03a9"
    mode = {"attract": "attract (Start -> menu)", "menu": f"menu [{MENU[ui.menu_idx].strip().decode()}] (Select/R cycle, Start enter, L back)"}.get(ui.mode)
    if mode is None:
        mode = f"PSU · {ui.page}-page  output={'ON' if ui.output else 'off'}{' (Start again = exit)' if not ui.output and ui.mode=='psu' else ''}"
    return [
        f" {mode}",
        f" source: {prof:20s} contract: {ui.contract[0]} mV/{ui.contract[1]} mA ({ui.contract[2]}){pend}{ka}",
        f" load: {load:8s} measured: {mv} mV  {ma} mA   (psu setpoint {ui.mv} mV / {ui.ma} mA)",
        " keys: \u2190\u2192/l/r L/R (hold=repeat, together=leave PSU) · Space Select · Enter Start/output · p source · o load · q quit",
    ]


# --- terminal -----------------------------------------------------------------
def run():
    import termios
    import select as sel

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        import tty
        tty.setcbreak(fd)
        ui = Ui()
        buf = b""
        while True:
            now = time.monotonic()
            r, _, _ = sel.select([sys.stdin], [], [], 0.03)
            if r:
                buf += os_read(fd)
                while buf:
                    k, n = parse_key(buf)
                    if k == "pending":
                        break
                    buf = buf[n:]
                    if k is None:
                        continue
                    if k == "quit":
                        return
                    if k in ("select", "start", "src", "load"):
                        if now - ui.debounce.get(k, 0) < 0.25:
                            continue
                        ui.debounce[k] = now
                    ui.key(k, now)
            ui.tick(now)
            fb, eyes = ui.draw(now)
            sys.stdout.write(frame(fb, eyes, status_lines(ui, now)))
            sys.stdout.flush()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def os_read(fd):
    import os
    try:
        return os.read(fd, 32)
    except OSError:
        return b""


def parse_key(buf):
    """Return (key, consumed); ("pending", 0) if an escape sequence is still arriving."""
    if buf.startswith(b"\x1b"):
        if len(buf) < 2:
            return "pending", 0
        if buf[1] == 0x5B:  # CSI: ESC [ params final
            for i in range(2, len(buf)):
                if 0x40 <= buf[i] <= 0x7E:  # final byte
                    seq = buf[:i + 1]
                    if seq in (b"\x1b[D", b"\x1b[A"):
                        return "l", i + 1
                    if seq in (b"\x1b[C", b"\x1b[B"):
                        return "r", i + 1
                    return None, i + 1
            if len(buf) > 16:  # runaway sequence, drop it
                return None, len(buf)
            return "pending", 0
        if buf[1] == 0x4F:  # SS3: ESC O x (F-keys etc.)
            return ("pending", 0) if len(buf) < 3 else (None, 3)
        return None, 2  # alt-key: consume and ignore
    c = buf[:1]
    if c in (b"\r", b"\n"):
        return "start", 1
    if c == b" ":
        return "select", 1
    if c == b"l":
        return "l", 1
    if c == b"r":
        return "r", 1
    if c == b"p":
        return "src", 1
    if c == b"o":
        return "load", 1
    if c in (b"q", b"\x03"):
        return "quit", 1
    return None, 1


# --- headless selftest ---------------------------------------------------------
def selftest():
    ui = Ui()
    now = 0.0

    def advance(dt=0.04):
        nonlocal now
        now += dt
        ui.tick(now)
        fb, eyes = ui.draw(now)  # must not raise
        return fb, eyes

    for _ in range(10):
        advance()
    ui.key("start", now)  # attract -> menu
    assert ui.mode == "menu"
    for _ in range(40):
        advance()
    ui.key("select", now); advance()
    ui.key("select", now); advance()
    ui.key("select", now); advance()
    assert ui.menu_idx == 3, ui.menu_idx
    ui.key("start", now)  # menu -> psu
    assert ui.mode == "psu" and not ui.output
    assert ui.splash_part == 0
    now += 2.5  # part 1 (pinout) -> part 2
    advance()
    assert ui.splash_part == 1
    now += 2.0  # part 2 ends naturally
    advance()
    assert ui.splash_part is None
    assert ui.mv == 5000, ui.mv  # dial starts at the live 5V contract
    for _ in range(40):  # step up to 9.0 V
        ui.key("r", now); advance()
    assert ui.mv == 9000, ui.mv
    ui.key("select", now); advance()  # -> set, I active
    assert ui.page == "seti"
    for _ in range(5):
        ui.key("r", now); advance()
    assert ui.ma == 1000, ui.ma
    ui.key("select", now); advance()  # -> read
    assert ui.page == "read"
    ui.key("r", now); advance()  # L/R still nudges voltage while monitoring
    assert ui.mv == 9100, ui.mv
    for _ in range(12):  # settle the request before enabling
        advance()
    ui.key("start", now); advance()  # output ON
    assert ui.output
    v, i = ui.measurements()
    assert (v, i) == (9100, 0), (v, i)  # open load
    ui.key("load", now); advance()  # 100 ohm
    v, i = ui.measurements()
    assert i == 91, (v, i)
    ui.key("load", now); ui.key("load", now); ui.key("load", now)  # 4 ohm: CC
    v, i = ui.measurements()
    assert i == 1000 and v == 4000, (v, i)  # drooped to I*R at the 1 A limit
    ui.key("start", now); advance()  # output off
    assert not ui.output
    for _ in range(18):  # hold L+R ~0.7 s: leave PSU
        ui.key("l", now)
        if ui.mode != "psu":
            break
        ui.key("r", now)
        if ui.mode != "psu":
            break
        advance()
    assert ui.mode == "menu" and not ui.output
    ui.key("src", now); advance()  # replug: fixed-only charger
    ui.key("start", now); advance()  # menu is still on PSU -> enter
    assert ui.mode == "psu"
    assert ui.splash_part == 0
    ui.key("select", now); advance()  # any button skips the whole splash
    assert ui.splash_part is None
    assert ui.mv == 5000, ui.mv  # 5V is covered, dial keeps the contract value
    ui.key("r", now); advance()
    assert ui.mv == 9000, ui.mv  # islands jump in 1 V steps
    ui.key("l", now); advance()
    assert ui.mv == 5000, ui.mv
    ui.key("src", now); advance()  # dumb 5V port
    assert not ui.output
    assert ui.mv == 5000
    ui.key("r", now); advance()
    assert ui.mv == 5000  # single-point domain does not move
    # --- refused changes: fixed contracts renegotiate, legacy has no limit ---
    ui.key("select", now); advance()          # setv -> seti (dumb 5V)
    ui.key("r", now); advance()               # current change refused
    assert ui.blink == "a" and ui.ma == 500 and ui.limit_digits() == "---"
    now += 0.05
    advance(0.05)
    assert ui.blink_hides("a", now)           # mid-blink: field hidden
    now += 0.6
    advance(0.6)
    assert not ui.blink_hides("a", now)       # blink done
    ui.key("src", now); advance()             # -> mixed (cycle stop)
    ui.key("src", now); advance()             # -> PPS charger
    ui.key("select", now); advance()          # seti -> read
    for _ in range(40):                       # 5.0 -> 9.0 V, output off
        ui.key("r", now); advance()
    assert ui.mv == 9000
    for _ in range(12):
        advance()                             # settle
    ui.key("start", now); advance()           # output ON (PPS)
    assert ui.output
    ui.key("r", now); advance()               # in-range nudge with output on: allowed
    assert ui.mv == 9100 and ui.blink is None
    ui.key("src", now); advance()             # -> fixed-only (output auto-off)
    assert not ui.output
    for _ in range(12):
        advance()
    ui.key("start", now); advance()           # output ON at the 9V island
    assert ui.output
    ui.key("r", now); advance()               # island hop with output on: refused
    assert ui.mv == 9000 and ui.blink == "v"
    assert ui.contract == (9000, 2500, "fixed")  # grant = the PDO max, not our op current
    assert ui.limit_digits() == "250"         # A shows the source-provided value
    ui.key("start", now); advance()           # output off: allowed again
    now += 0.65
    advance(0.65)                             # let the refusal blink finish
    ui.key("r", now); advance()
    assert ui.mv == 12000 and ui.blink is None
    ui.key("select", now); advance()          # read -> setv
    ui.key("select", now); advance()          # setv -> seti (12V island)
    ui.key("r", now); advance()               # current change refused on fixed
    assert ui.blink == "a" and ui.ma == 500
    # --- mixed source: PPS span with a fixed island on top ---
    ui.key("src", now); advance()              # -> dumb 5V (dial clamps)
    ui.key("src", now); advance()              # -> mixed fixed+PPS
    assert ui.mv == 5000                       # inside the PPS span
    ui.key("select", now); advance()          # seti -> read
    for _ in range(40):                       # 5.0 -> 9.0 V, still PPS
        ui.key("r", now); advance()
    assert ui.mv == 9000 and ui.blink is None
    ui.key("select", now); advance()          # read -> setv
    ui.key("select", now); advance()          # setv -> seti: PPS limit editable
    ui.key("r", now); advance()
    assert ui.ma == 600 and ui.blink is None
    ui.mv = 16000                              # jump to the span top (steps covered)
    ui.negotiate(ui.mv, ui.ma, now)
    for _ in range(12):
        advance()
    ui.key("select", now); advance()          # seti -> read
    ui.key("r", now); advance()               # cross onto the 20V island (off: ok)
    assert ui.mv == 20000
    assert ui.limit_digits() == "500"          # the island's own 5A contract
    for _ in range(12):
        advance()
    ui.key("start", now); advance()           # output ON on the island
    assert ui.output
    ui.key("l", now); advance()                # back toward the span: refused
    assert ui.mv == 20000 and ui.blink == "v"
    now += 0.65; advance()                    # blink finishes
    # --- APDO boundaries: only same-object re-requests are seamless ---
    ui.key("start", now); advance()           # output off
    ui.mv = 10000                              # jump down (steps covered)
    ui.negotiate(ui.mv, ui.ma, now)
    for _ in range(12):
        advance()                             # settles: best APDO covering 10 V = 3.3-11/5 A
    ui.key("start", now); advance()           # output ON
    assert ui.active.ma == 5000 and ui.active.hi == 11000
    ui.key("r", now); advance()
    assert ui.mv == 10100 and ui.blink is None  # same object: fine while live
    ui.mv = 10900; ui.negotiate(ui.mv, ui.ma, now)
    for _ in range(12):
        advance()
    ui.key("r", now); advance()
    assert ui.mv == 11000 and ui.blink is None  # the hi edge is still inside the object
    ui.key("r", now); advance()
    assert ui.mv == 11000 and ui.blink == "v"   # 11.1 V = another object: refused
    ui.key("start", now); advance()            # output off: allowed again
    now += 0.65; advance()
    ui.key("r", now); advance()
    assert ui.mv == 11100 and ui.blink is None
    for _ in range(12):
        advance()                              # re-picks the 3.3-16 V/3 A object
    assert ui.active.ma == 3000 and ui.active.hi == 16000
    ui.key("start", now); advance()            # ON on the wider object
    ui.key("l", now); advance()
    assert ui.mv == 11000 and ui.blink is None  # back over the old boundary: same object now
    ui.ma = 4000
    ui.key("select", now); advance()           # read -> setv
    ui.key("select", now); advance()           # setv -> seti
    ui.key("r", now); advance()
    assert ui.ma == 3000, ui.ma                 # live cap = the contracted object's 3 A
    ui.key("src", now); advance()              # alive collapse (a real replug = reboot)
    assert not ui.output
    assert now < ui.cue_until
    _, eyes = ui.draw(now)
    assert eyes == [BRIGHT, BRIGHT]             # one-shot "it died" flash
    now += 0.4; advance()
    _, eyes = ui.draw(now)
    assert eyes == [0, 0]                       # then eyes stay the output truth
    print("selftest PASS")


# --- headless snapshot mode -----------------------------------------------------
RAMP = " .:-=+*#%@"


def snapshot(ui, now, label):
    fb, eyes = ui.draw(now)
    rows = [[0] * WIDTH]
    for c in EYE_COLS:
        rows[0][c] = eyes[0 if c == EYE_COLS[0] else 1]
    rows.append([0] * WIDTH)
    rows += fb
    print(f"--- {label} " + "-" * (34 - len(label)))
    for r in rows:
        print("  |" + "".join(RAMP[min(9, v * 10 // 256)] for v in r) + "|")
    v, i = ui.measurements()
    print(f"  (measured {v} mV, {i} mA; eyes {eyes})")


def snaps():
    ui = Ui()
    now = 0.0

    def adv(dt=0.04):
        nonlocal now
        now += dt
        ui.tick(now)
        ui.draw(now)

    for _ in range(10):
        adv()
    snapshot(ui, now, "attract (snowfall)")
    ui.key("start", now)
    for _ in range(40):
        adv()
    for _ in range(3):  # Tetris -> PSU entry
        ui.key("select", now)
        adv()
    for _ in range(30):  # let the name scroll in
        adv()
    snapshot(ui, now, "menu, PSU selected")
    ui.key("start", now)
    for _ in range(5):
        adv()
    snapshot(ui, now, "splash 1/2: pinout hint")
    now += 2.5
    adv()
    snapshot(ui, now, "splash 2/2: dV/cA (canvas)")
    ui.key("select", now)  # any button skips the splash
    adv()
    for _ in range(73):  # 5.0 -> 12.3 V
        ui.key("r", now)
        adv()
    adv()
    snapshot(ui, now, "set page, V active @ 12.3V / 0.5A")
    ui.key("select", now)
    adv()
    for _ in range(10):  # 0.5 -> 1.5 A
        ui.key("r", now)
        adv()
    snapshot(ui, now, "set page, I active @ 12.3V / 1.5A")
    ui.key("select", now)  # set I -> read
    adv()
    for _ in range(12):  # let the last request settle (mock PD round trip)
        adv()
    ui.key("start", now)  # output ON
    for _ in range(3):
        adv()
    for _ in range(4):  # cycle load to 4 ohm
        ui.key("load", now)
    adv()
    snapshot(ui, now, "read page, 4 ohm load in CC (drooped)")
    print("snapshots done")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
    elif "--snap" in sys.argv:
        snaps()
    else:
        run()
