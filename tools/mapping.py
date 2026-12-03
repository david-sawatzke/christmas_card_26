#!/usr/bin/env python

from itertools import chain, product, combinations, combinations_with_replacement
from functools import partial

# LQFP48; USB and CC already excluded
lqfp48_pins = {f'A{i}' for i in range(24)} \
    .union({f'B{i}' for i in range(14)}) \
    .union({'C18', 'C19'})
lqfp48_rst = 'A21'
# QFN28; USB and CC already excluded
# IMPORTANT! Do `%s/'B1'/'B5'/g` before using this, because those pins are bonded together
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
    [                                ['C14'      ]          ]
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

#     CH1      CH2
tim3 = [
    [['A6' ], ['A7' ]],
    [['C19'], ['C18']],
    [['A3' ], ['A4' ]]
]

#    SCK    MOSI   MISO
spi = [
    ['A5' , 'A7' , 'A6'],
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

def fmt_pins(pins):
    return ' '.join(sorted(pins))

def fmt_s(s):
    return '; '.join((f'{k}: {v}' for k, v in s.items()))

def rst_gen(rst_pin, s, r):
    if rst_pin in r:
        s['rst'] = rst_pin
        yield r.difference({rst_pin})

def sdi_gen(s, r):
    if r.issuperset(sdi):
        s['sdi'] = fmt_pins(sdi)
        yield r.difference(sdi)

def ws2812_gen(s, r):
    mosi = (i[1] for i in spi)
    for io in r.intersection(mosi):
        s['ws2812'] = io
        yield r.difference({io})

# def tim_gen(group_count, tim):
#     for comb in combinations_with_replacement(enumerate(tim), group_count):
#         mappings, pins = zip(*comb)
#         for concrete_pins in product(*chain.from_iterable(pins)):
#             yield mappings, concrete_pins
#
# def leds_gen(n, group_count, timers, s, r):
#     for comb in product(*map(partial(tim_gen, group_count), timers)):
#         mappings, pins = zip(*comb)
#         for comb_pins in combinations(r.intersection(chain.from_iterable(pins)), n):
#             s['leds'] = f'{', '.join((' '.join(map(str, i)) for i in mappings))}, {fmt_pins(comb_pins)}'
#             yield r.difference(comb_pins)

# ✨ AI enhanced ✨
def leds_gen(n, timers, s, r):
    def can_assign_distinct_channels(pins, channel_options):
        """Can each selected pin be assigned to a different channel?"""
        choices = {
            pin: [i for i, options in enumerate(channel_options) if pin in options]
            for pin in pins
        }

        if any(not channels for channels in choices.values()):
            return False

        # Assign the most constrained pins first.
        ordered_pins = sorted(pins, key=lambda pin: len(choices[pin]))
        channel_to_pin = {}

        def augment(pin, seen_channels):
            for channel in choices[pin]:
                if channel in seen_channels:
                    continue
                seen_channels.add(channel)

                if (channel not in channel_to_pin
                        or augment(channel_to_pin[channel], seen_channels)):
                    channel_to_pin[channel] = pin
                    return True

            return False

        return all(augment(pin, set()) for pin in ordered_pins)

    timer_modes = [
        combinations_with_replacement(enumerate(timer), group_count)
        for timer, group_count in timers
    ]

    for selected_modes in product(*timer_modes):
        mappings = []
        channel_options = []

        for timer_mode in selected_modes:
            mappings.append(tuple(index for index, _ in timer_mode))
            for _, timer_row in timer_mode:
                channel_options.extend(map(set, timer_row))

        candidates = set().union(*channel_options).intersection(r)

        for led_pins in combinations(candidates, n):
            if not can_assign_distinct_channels(led_pins, channel_options):
                continue

            mapping_text = ', '.join(
                ' '.join(map(str, indices)) for indices in mappings
            )
            s['leds'] = f'{mapping_text}, {fmt_pins(led_pins)}'
            yield r.difference(led_pins)

def adc_gen(n, s, r):
    for pins in combinations(r.intersection(adc), n):
        s['adc'] = fmt_pins(pins)
        yield r.difference(pins)

def nfc_gen(require_combined_pin, s, r):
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

def isense_gen(s, r):
    for i, concrete_opa in enumerate(opa):
        for p, o in product(concrete_opa[0], concrete_opa[2]):
            if r.issuperset({p, o}):
                s['isense'] = f'opa{i+1} {p} {o}'
                yield r.difference({p, o})

def uart_gen(n, s, r):
    for comb in combinations(enumerate(uart), n):
        comb_indices, comb_pins = zip(*comb)
        for af in product(*comb_pins):
            all_uart_pins = {pin for uart_pins in af for pin in uart_pins}
            if len(all_uart_pins) == 2 * n and r.issuperset(all_uart_pins):
                s['uart'] = ', '.join((f'uart{i+1} {fmt_pins(pins)}' for i, pins in zip(comb_indices, af)))
                yield r.difference(all_uart_pins)

def io_touch_gen(n, s, r):
    adc_r = r.intersection(adc)
    for spi_pins in spi:
        spi_touch_pins = {spi_pins[0], spi_pins[2]}
        ws2812_pin = spi_pins[1]
        if not adc_r.issuperset(spi_touch_pins) or ws2812_pin not in r:
            continue
        adc_r2 = adc_r.difference({ws2812_pin})
        for uart_index, uart_pins in enumerate(uart):
            for concrete_uart_pins in uart_pins:
                if not adc_r2.issuperset(concrete_uart_pins):
                    continue
                io_pins = spi_touch_pins.union(concrete_uart_pins)
                if len(io_pins) > n:
                    continue
                for additional_pins in combinations(adc_r2.difference(io_pins), n - len(io_pins)):
                    touch_pins = io_pins.union(additional_pins)
                    def fmt_touch_pin(pin):
                        functions = 'touch'
                        if pin == spi_pins[0]:
                            functions += '/sck'
                        elif pin == spi_pins[2]:
                            functions += '/miso'
                        else:
                            functions += '/cs'
                        if pin == concrete_uart_pins[0]:
                            functions += '/rx'
                        elif pin == concrete_uart_pins[1]:
                            functions += '/tx'

                        return f'{functions} {pin}'
                    s['touch/io'] = f'uart{uart_index+1}, ws2812/mosi {ws2812_pin} {' '.join(map(fmt_touch_pin, sorted(touch_pins)))}'
                    yield r.difference(touch_pins).difference({ws2812_pin}), uart_index

def tx_gen(prev, s, r):
    for r2, occupied_uart_index in prev(s, r):
        for uart_index, uart_pins in enumerate(uart):
            if uart_index == occupied_uart_index:
                continue
            for concrete_uart_pins in uart_pins:
                tx = concrete_uart_pins[1]
                if tx not in r2:
                    continue
                s['tx'] = tx
                yield r2.difference({tx})

def print_gen(s, r):
    s['rem'] = fmt_pins(r)
    print(fmt_s(s))
    yield r

def chain_generators(all_pins, first_generator, *generators):
    s = {}
    generator_chain = first_generator(s, all_pins)
    for i in generators:
        generator_chain = chain.from_iterable(map(partial(i, s), generator_chain))
    for _ in generator_chain:
        pass

if __name__ == '__main__':
    adc.difference_update(adc_errata)

    # chain_generators(lqfp48_pins,
    #                  partial(rst_gen, lqfp48_rst),
    #                  ws2812_gen,
    #                  partial(leds_gen, 10, ((tim1, 1), (tim2, 1), (tim3, 1))),
    #                  isense_gen,
    #                  partial(adc_gen, 5),
    #                  partial(nfc_gen, True),
    #                  partial(uart_gen, 2),
    #                  print_gen)
    chain_generators(qfn28_pins,
                     partial(leds_gen, 10, ((tim1, 2), (tim2, 2))),
                     # partial(leds_gen, 10, ((tim1, 2), (tim2, 1))),
                     isense_gen,
                     partial(adc_gen, 1),
                     lambda s, r: (r for r, _ in io_touch_gen(4, s, r)),
                     # partial(tx_gen, partial(io_touch_gen, 4)),
                     partial(nfc_gen, True),
                     print_gen)
