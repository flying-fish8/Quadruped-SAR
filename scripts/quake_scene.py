"""Expanded earthquake station using the existing terrain and rescue contracts."""
import math
import re

from disaster_scene import scene as disaster_scene
from m24_scenes import victim
from showcase_scene import spectator_layer
from scene_view import viewpoint

WEST, EAST = -6.20, 6.48
SOUTH, NORTH = -2.94, 4.70
WALL = .12
WEST_GATE = (-1.28, .44)
EAST_GATE = (-1.72, -.06)

VIEWPOINT = viewpoint((7.6, -12.4, 16.4), (.14, .88, .2), .96, exposure=1.23)


def obstacle(name, center, size, yaw=0, color=(.55, .52, .49)):
    return f'''SolidBox {{
  name "{name}"
  translation {' '.join(map(str, center))}
  rotation 0 0 1 {yaw}
  size {' '.join(map(str, size))}
  appearance PBRAppearance {{ baseColor {' '.join(map(str, color))} roughness .91 metalness 0 }}
}}
'''


def side_wall(name, x, opening):
    result = []
    for end, (lo, hi) in zip(('south', 'north'), ((SOUTH, opening[0]), (opening[1], NORTH))):
        result.append(obstacle(f'{name} {end} surviving wall', (x, (hi+lo)/2, .55), (WALL, hi-lo, 1.10)))
    return ''.join(result)


def wall_between(name, start, end, width, height, color):
    x, y = start
    dx, dy = end[0]-x, end[1]-y
    return obstacle(name, (x+dx/2, y+dy/2, height/2),
                    (math.hypot(dx, dy)+.03, width, height), math.atan2(dy, dx), color)


def ridge_approach(world):
    # Keep the main crossing narrow enough to lead onto the rib centreline.
    rail = (.55, .58, .64)
    approach_rail = wall_between('ridge north entry rail', (-.33, 1.225), (-.02, 1.225), .08, .80, rail)
    approach_rail += wall_between('ridge north taper', (-.02, 1.225), (.40, 1.085), .08, .80, rail)
    approach_rail += obstacle('85 mm ridge side wall 1', (.795, 1.085, .40), (.79, .08, .80), color=rail)

    wall = (.48, .56, .55)
    partition = wall_between('ridge approach chamfer', (-1.44, 1.81), (-.32, 1.27), WALL, 1.10, wall)
    partition += obstacle('north wing partition', (.445, 1.27, .55), (1.53, WALL, 1.10), color=wall)
    for name, replacement in (('85 mm ridge side wall 1', approach_rail), ('north wing partition', partition)):
        world, count = re.subn(rf'SolidBox \{{ name "{re.escape(name)}"[^}}]+\}}\s*\}}\n', replacement, world)
        if count != 1:
            raise ValueError(f'Missing source obstacle for the earthquake station: {name}')
    # Keep the marker on-axis and in view from the far end of the crossing.
    marker = victim('ridge room marker', 2.71, .97)
    if marker not in world:
        raise ValueError('Missing source ridge room marker for the earthquake station')
    return world.replace(marker, victim('ridge room marker', 2.71, .77), 1)


def fit_rubble_bed(world):
    # Span the east gate with seven rows, leaving the low-roof handoff and the gate runout flat.
    def place(match):
        if int(match[2]) >= 7:
            return ''
        x, y = float(match[3]), float(match[4])
        return f'{match[1]}{x+1.36} {y+.12}{match[5]}'

    stone = r'(SolidBox \{ name "debris stone (\d+)-\d+" translation )([^ ]+) ([^ ]+)([^}]+\}\s*\}\n)'
    world, count = re.subn(stone, place, world)
    if count != 54:
        raise ValueError('Missing source rubble bed for the earthquake station')
    return world


def earthquake_geometry():
    # Physical blockwork and equipment have matching visible and collision bounds.
    width, depth = EAST-WEST+WALL, NORTH-SOUTH+WALL
    for label, y in (('south', SOUTH), ('north', NORTH)):
        yield obstacle(f'quake {label} perimeter', ((EAST+WEST)/2, y, .55), (width, WALL, 1.10))
    for label, x in (('west', WEST), ('east', EAST)):
        yield obstacle(f'quake {label} perimeter', (x, (NORTH+SOUTH)/2, .55), (WALL, depth, 1.10))

    yield side_wall('west wing', -3.48, WEST_GATE)
    yield side_wall('east wing', 3.53, EAST_GATE)
    # Guide annex traffic south of the blind corner opposite the ridge exit.
    yield wall_between('east gate corner buttress', (2.98, .40), (3.53, EAST_GATE[1]),
                       WALL, 1.10, (.55, .52, .49))
    yield obstacle('west snapped partition', (-5.69, 1.33, .39), (.91, .19, .78))
    yield obstacle('west snapped wall foot', (-5.16, 1.33, .19), (.29, .24, .38), -.12)
    yield obstacle('east broken partition', (5.95, 1.47, .41), (.97, .18, .82))
    yield obstacle('east broken wall foot', (5.41, 1.47, .16), (.25, .24, .32), .22)

    yield obstacle('collapsed west shelving frame', (-5.57, -2.07, .16),
                   (.91, .51, .32), .21, (.30, .35, .36))
    yield obstacle('displaced equipment crate', (5.83, -.83, .27),
                   (.46, .52, .54), -.31, (.34, .37, .36))
    yield obstacle('fallen east equipment rack', (6.02, 3.41, .17),
                   (.58, .92, .34), -.18, (.28, .34, .36))
    yield obstacle('west service console casing', (-3.82, 2.64, .29),
                   (.38, .67, .58), .17, (.36, .42, .42))

    fragments = [
        (-5.17, -2.43, .19, .22, .22, .42), (-5.75, -2.52, .25, .28, .24, -.28),
        (-5.74, 1.71, .21, .30, .23, .22), (-5.90, 1.87, .16, .19, .23, -.36),
        (-5.56, 1.57, .16, .21, .17, .18), (-4.06, 2.88, .18, .22, .23, .43),
        (5.95, -1.29, .21, .24, .29, .55), (6.14, -.53, .19, .24, .20, -.50),
        (5.78, 1.83, .17, .24, .21, .31), (6.08, 1.99, .21, .27, .21, -.37),
        (5.53, 1.63, .16, .20, .16, .56), (6.01, 2.83, .18, .21, .26, .32),
        (5.84, -2.51, .26, .42, .34, .41), (5.51, -2.65, .19, .27, .32, -.21),
        (6.08, -2.63, .29, .36, .29, -.38),
    ]
    for index, (x, y, h, width, depth, yaw) in enumerate(fragments, 1):
        yield obstacle(f'quake broken concrete {index}', (x, y, h/2), (width, depth, h), yaw)

    for name, x, y in (('west annex marker', -5.36, 3.47), ('east annex marker', 5.51, 3.19)):
        # Monocular ranging uses the unchanged 400 mm cylinder diameter.
        yield f'Victim {{ name "{name}" translation {x} {y} .625 height 1.25 }}\n'


def scene(seed):
    world = disaster_scene('disaster-rough', seed)
    world = world.replace('Quadruped-SAR / integrated disaster', 'Quadruped-SAR / Earthquake research station')
    world = world.replace('Floor { size 8 8', 'Floor { translation .14 .88 0 size 13.7 8.85', 1)
    world, removed = re.subn(r'SolidBox \{ name "(?:south|north|west|east) wall"[^}]+\}\s*\}\n', '', world)
    if removed != 4:
        raise ValueError('Missing source perimeter for the earthquake station')
    world = fit_rubble_bed(ridge_approach(world))
    world = world.replace('DEF SDUOG_A', ''.join(earthquake_geometry()) + 'DEF SDUOG_A', 1)
    return spectator_layer(world, 'EarthquakeStationDecor', VIEWPOINT)
