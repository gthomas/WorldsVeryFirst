'''
Bridge compensation calculator.

Works out how far past the scale length each string's break point should sit
so the 12th fret (or any fret you like) plays in tune.

usage: python intonation_calc.py [scale_in] [action_mm] [fret]
       defaults are 24.75 1.8 12

A fretted note comes out sharp for two reasons:

  1. stiffness - a stiff wire can't bend sharply over the saddle or the fret,
     so it vibrates as if it were a little shorter than it is.
  2. stretch - pushing the string down to the fret stretches it, which raises
     the tension, which raises the pitch.

Moving the break point back flattens the fretted note relative to the open one,
so we work out how sharp each effect makes the note and move it back that far.
'''
import math
import sys


# steel
YOUNGS_MODULUS = 200e9   # Pa
STEEL_DENSITY = 7850.0   # kg/m^3

# how firmly the saddle and fret hold the string. 2.0 would be fully clamped
# at both ends. real bridges behave closer to 1.0, which lines up with what
# luthiers actually do. nudge it if your measurements disagree.
CLAMP = 1.0

INCH = 0.0254                          # m
LB_PER_IN_TO_KG_PER_M = 0.45359237 / INCH
NEWTONS_PER_LB = 4.448

OPEN_STRING_HZ = {
    'E1': 329.63,
    'B': 246.94,
    'G': 196.00,
    'D': 146.83,
    'A': 110.00,
    'E6': 82.41,
}

# string sets. gauge and core are in inches.
#
# for wound strings only the core wire counts for stiffness and stretch,
# the wraps just add weight. the core sizes and unit weights here are typical
# for nickel roundwounds, not any one maker's spec, so swap in your maker's
# numbers if you have them. plain strings get their weight worked out from the gauge.
STRING_SETS = {
    'p11 (11-49, plain G)': [
        {'name': 'E1', 'gauge': 0.011, 'core': 0.011},
        {'name': 'B', 'gauge': 0.014, 'core': 0.014},
        {'name': 'G', 'gauge': 0.018, 'core': 0.018},
        {'name': 'D', 'gauge': 0.028, 'core': 0.0135, 'unit_weight': 0.00015333},
        {'name': 'A', 'gauge': 0.038, 'core': 0.0170, 'unit_weight': 0.00026590},
        {'name': 'E6', 'gauge': 0.049, 'core': 0.0200, 'unit_weight': 0.00042420},
    ],
    'w11 (11-50, wound G)': [
        {'name': 'E1', 'gauge': 0.011, 'core': 0.011},
        {'name': 'B', 'gauge': 0.015, 'core': 0.015},
        {'name': 'G', 'gauge': 0.022, 'core': 0.0120, 'unit_weight': 0.00009600},
        {'name': 'D', 'gauge': 0.030, 'core': 0.0140, 'unit_weight': 0.00017320},
        {'name': 'A', 'gauge': 0.040, 'core': 0.0175, 'unit_weight': 0.00029420},
        {'name': 'E6', 'gauge': 0.050, 'core': 0.0200, 'unit_weight': 0.00044210},
    ],
}

# what's in bridge_top.py right now (mm past scale), so we can compare
CURRENT_PRESETS = {
    'p11 (11-49, plain G)': {'E6': 4.3, 'A': 3.5, 'D': 2.9, 'G': 3.6, 'B': 3.0, 'E1': 1.6},
    'w11 (11-50, wound G)': {'E6': 4.3, 'A': 3.5, 'D': 2.9, 'G': 2.6, 'B': 3.0, 'E1': 1.6},
}


def mass_per_meter(string):
    # wound strings come with a unit weight, plain ones we can just work out
    if 'unit_weight' in string:
        return string['unit_weight'] * LB_PER_IN_TO_KG_PER_M

    radius = string['gauge'] * INCH / 2
    return STEEL_DENSITY * math.pi * radius ** 2


def tension(string, scale):
    # from the wave equation: f = (1 / 2L) * sqrt(T / mu)
    frequency = OPEN_STRING_HZ[string['name']]
    return mass_per_meter(string) * (2 * scale * frequency) ** 2


def stiffness_offset(string, scale):
    core = string['core'] * INCH
    bending_stiffness = YOUNGS_MODULUS * math.pi * core ** 4 / 64   # E * I

    return CLAMP * math.sqrt(bending_stiffness / tension(string, scale))


def stretch_offset(string, scale, action, fret):
    core = string['core'] * INCH
    area = math.pi * core ** 2 / 4

    # pushing the string down by `action` at the fret stretches it a little
    # on either side of the fret
    nut_to_fret = scale * (1 - 2 ** (-fret / 12))
    fret_to_saddle = scale - nut_to_fret
    extra_length = action ** 2 / 2 * (1 / nut_to_fret + 1 / fret_to_saddle)

    # more length means more tension, and more tension means a sharper note
    extra_tension = YOUNGS_MODULUS * area * extra_length / scale
    how_sharp = extra_tension / (2 * tension(string, scale))

    # moving the saddle back by s flattens fret n by (s / L) * (2^(n/12) - 1),
    # so solve that for s
    return scale * how_sharp / (2 ** (fret / 12) - 1)


def compensation(string, scale, action, fret):
    stiffness = stiffness_offset(string, scale)
    stretch = stretch_offset(string, scale, action, fret)
    return stiffness, stretch, stiffness + stretch


def print_set(set_name, scale, action, fret):
    print(set_name)
    print('  string  gauge  tension   stiffness  stretch   total  preset')

    for string in STRING_SETS[set_name]:
        stiffness, stretch, total = compensation(string, scale, action, fret)
        pounds = tension(string, scale) / NEWTONS_PER_LB
        preset = CURRENT_PRESETS[set_name][string['name']]

        print('  {:6}  {:.3f}  {:5.1f} lb  {:9.2f}  {:7.2f}  {:6.2f}  {:6.1f}'.format(
            string['name'], string['gauge'], pounds,
            stiffness * 1000, stretch * 1000, total * 1000, preset))
    print()


def main():
    args = sys.argv[1:]
    scale_in = float(args[0]) if len(args) > 0 else 24.75
    action_mm = float(args[1]) if len(args) > 1 else 1.8
    fret = int(args[2]) if len(args) > 2 else 12

    scale = scale_in * INCH
    action = action_mm / 1000

    print('scale {} in, action {} mm at fret {}, clamp {}\n'.format(scale_in, action_mm, fret, CLAMP))
    for set_name in STRING_SETS:
        print_set(set_name, scale, action, fret)

    print('all offsets in mm past the scale length.')
    print('"preset" is what bridge_top.py uses now, from luthier practice.')


if __name__ == '__main__':
    main()
