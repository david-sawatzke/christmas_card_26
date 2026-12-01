#!/usr/bin/env python3

from itertools import product, combinations
from functools import partial

# LQFP48; USB and CC already excluded
lqfp48_pins = {f'A{i}' for i in range(24)} \
    .union({f'B{i}' for i in range(14)}) \
    .union({'C18', 'C19'})
lqfp48_rst = 'A21'
# QFN28; USB and CC already excluded
qfn28_pins = {f'A{i}' for i in range(8)} \
    .union({f'B{i}' for i in range(3, 13)}) \
    .union({'B0', 'B1', 'C0', 'C3', 'C18', 'C19'})

#      DIO    DCK
sdi = {'C18', 'C19'}

#     CH1    C1N      CH2    C2N      CH3    C3N      CH4
tim1 = [
    [['B9',  'B6' ], ['B10', 'B7' ], ['B11', 'B8'],  ['C16']],
    [['B9',  'A7' ], ['B10', 'B0' ], ['B11', 'B1'],  ['C16']],
    [['B9',  'B6' ], ['B10', 'B7' ], ['B11', 'B8'],  ['B12']],
    [['C0',  'C5' ], ['C1' , 'C6' ], ['C2' , 'C7'],  ['C3' ]],
    # [                                ['H3'       ]          ]
]

#     CH1    C1N      CH2    C2N      CH3    C3N      CH4
tim2 = [
    [['A0' , 'A21'], ['A1' , 'A22'], ['A2' , 'A23'], ['A3' ]],
    [['B21', 'A12'], ['B15', 'A13'], ['A2' , 'A14'], ['A3' ]],
    [['A0' , 'C3' ], ['A1' , 'A22'], ['B3' , 'A23'], ['B4' ]],
    [['B21', 'A12'], ['B15', 'A13'], ['B3' , 'A14'], ['B4' ]],
    [['B16', 'C1' ], ['B17', 'C2' ], ['B18', 'C3' ], ['B19']],
    [['C19', 'C18'], ['A12', 'B12'], ['A13', 'B3' ], ['C0' ]],
    [['C19', 'B11'], ['C14', 'B12'], ['C15', 'B3' ], ['C0' ]]
]

#    CH1    CH2
tim3 = [
    ['A6' , 'A7' ],
    ['C19', 'C18'],
    ['A3' , 'A4' ]
]

mosi = {'A7', 'A9', 'A10', 'C7'}

#    SCK   MOSI MISO
spi = [
    ['A5'   'A7' , 'A6'],
    ['B15', 'A9' , 'A8'],
    ['A11', 'A10', 'A9'],
    ['C5' , 'C7' , 'C6']
]

#        RX     TX
uart = [
    [
        ['B11', 'B10'],
        ['A11', 'A10'],
        ['B11', 'B10'],
        ['B2' , 'A7' ]
    ], [
        ['A3' , 'A2' ],
        ['A19', 'A20'],
        ['A16', 'A15'],
        ['C1' , 'C0' ],
        ['A16', 'A15']
    ], [
        ['B4' , 'B3' ],
        ['C19', 'C18'],
        ['B14', 'A18'],
        ['B17', 'B16']
    ], [
        ['B1' , 'B0' ],
        ['A9' , 'A5' ],
        ['C17', 'C16'],
        ['A10', 'B9' ],
        ['C19', 'B13'],
        ['C16', 'C17']
    ]
]

#    SCL    SDA
i2c = [
    ['A10', 'A11'],
    ['A13', 'A14'],
    ['C16', 'C17'],
    ['C19', 'C18'],
    ['C17', 'C16'],
    ['C18', 'C19']
]

#    IO0    IO1
pioc = [
    ['C18', 'C19'],
    ['C7' , 'C19']
]

#     P0     P1       N0     N1      O
cmp = [
    [['C19', 'A0' ], ['C3',  'A23'], ['A1'] ],
    [['A12', 'A11'], ['A22', 'C3' ], ['B2'] ],
    [['A13', 'A14'], ['A2',  'C3' ], ['B3'] ]
]

#    P                      N               O
opa = [
    [['A7' , 'B3' , 'B7' ], ['A5' , 'B1' ], ['A4' , 'A2' ]],
    [['B0' , 'B8' , 'B4' ], ['A6' , 'B6' ], ['A3' , 'B5' ]]
]

adc = {'A0', 'A1', 'A2', 'A3', 'A4', 'A5', 'A6', 'A7', 'B0', 'B1', 'C0', 'C1', 'C2', 'C3'}
adc_errata = {'A3', 'A7', 'C1'}

adc.difference_update(adc_errata)

def fmt_pins(pins):
    return ' '.join(pins)

def fmt_s(s):
    return '; '.join((f'{k}: {v}' for k, v in s.items()))

def rst_gen(rst_pin, r, s):
    if rst_pin in r:
        s['rst'] = rst_pin
        yield r.difference({rst_pin})

def sdi_gen(r, s):
    if r.issuperset(sdi):
        s['sdi'] = fmt_pins(sdi)
        yield r.difference(sdi)

def ws2812_gen(r, s):
    for io in r.intersection(mosi):
        s['ws2812'] = io
        yield r.difference({io})

def tim_gen(tim, r):
    for i, af in enumerate(tim):
        for pn in product(*af):
            if r.issuperset(pn):
                yield i, pn, r.difference(pn)

def leds_gen(r, s):
    for i1, pins1, r1 in tim_gen(tim1, r):
        for i2, pins2, r2 in tim_gen(tim2, r1):
            for i3, pins3 in enumerate(tim3):
                if not r2.issuperset(pins3):
                    continue
                s['leds'] = f'tim1 {i1} {fmt_pins(pins1)}, tim2 {i2} {fmt_pins(pins2)}, tim3 {i3} {fmt_pins(pins3)}'
                yield r2.difference(pins3)

def leds_gen2(n, r, s):
    for i1, pins1, _ in tim_gen(tim1, r):
        for i2, pins2, _ in tim_gen(tim2, r):
            for i3, pins3 in enumerate(tim3):
                all_led_pins = set(pins1).union(pins2).union(pins3)
                for comb_pins in combinations(all_led_pins, n):
                    if not r.issuperset(comb_pins):
                        continue
                    s['leds'] = f'tim1 {i1}, tim2 {i2}, tim3 {i3} {fmt_pins(comb_pins)}'
                    yield r.difference(comb_pins)

def touch_gen(r, s):
    for pins in combinations(r.intersection(adc), 4):
        s['touch'] = fmt_pins(pins)
        yield r.difference(pins)

def nfc_gen(require_combined_pin, r, s):
    for i, concrete_cmp in enumerate(cmp):
        for p, n, o in product(*concrete_cmp):
            if not r.issuperset({p, n, o}):
                continue
            for pioc_pins in pioc:
                if not r.issuperset(pioc_pins) or len(set(pioc_pins).difference({p, n})) < 1:
                    continue
                pins = {p, n, o}.union(pioc_pins)
                if require_combined_pin and len(pins) > 4:
                    continue
                s['nfc'] = f'cmp{i+1} {fmt_pins((p, n, o))}, pioc {fmt_pins(pioc_pins)}'
                yield r.difference(pins)

def isense_gen(r, s):
    for i, concrete_opa in enumerate(opa):
        for p, n, o in product(*concrete_opa):
            if r.issuperset({p, n, o}):
                s['isense'] = f'opa{i+1} {p} {n} {o}'
                yield r.difference({p, n, o})

def uart_gen(n, r, s):
    for comb in combinations(enumerate(uart), n):
        comb_indices, comb_pins = zip(*comb)
        for af in product(*comb_pins):
            all_uart_pins = {pin for uart_pins in af for pin in uart_pins}
            if len(all_uart_pins) == 2 * n and r.issuperset(all_uart_pins):
                s['uart'] = ', '.join((f'uart{i+1} {fmt_pins(pins)}' for i, pins in zip(comb_indices, af)))
                yield r.difference(all_uart_pins)

def print_gen(r, s):
    s['rem'] = fmt_pins(r)
    print(fmt_s(s))
    yield r

def join_chain(all_pins, *args):
    s = {}
    def join(a, b):
        for r in a:
            yield from b(r, s)

    args_iter = iter(args)
    chain = next(args_iter)(all_pins, s)
    for i in args_iter:
        chain = join(chain, i)
    for _ in chain:
        pass

if __name__ == '__main__':
    join_chain(lqfp48_pins,
               partial(rst_gen, lqfp48_rst),
               ws2812_gen,
               leds_gen,
               isense_gen,
               touch_gen,
               partial(nfc_gen, True),
               partial(uart_gen, 2),
               print_gen)
    # join_chain(qfn28_pins,
    #            ws2812_gen,
    #            partial(leds_gen2, 9),
    #            isense_gen,
    #            touch_gen,
    #            partial(nfc_gen, True),
    #            partial(uart_gen, 1),
    #            print_gen)
