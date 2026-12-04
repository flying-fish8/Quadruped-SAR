"""Build the presentation map from physically commissioned disaster geometry."""
import re

from disaster_scene import scene as disaster_scene
from m24_scenes import box
from scene_view import viewpoint

ROOM_PALETTE = {
    '25 mm step': (.46, .56, .56),
    '274 mm ceiling': (.43, .56, .63),
    'roof bypass south seal': (.48, .58, .64),
    'roof bypass north seal': (.48, .58, .64),
    '85 mm ridge side wall 0': (.41, .52, .55),
    '85 mm ridge side wall 1': (.41, .52, .55),
    'ridge room side wall': (.49, .58, .54),
    'ridge room return': (.49, .58, .54),
    'north wing partition': (.48, .56, .55),
    'south wing partition': (.50, .56, .60),
    'occluding baffle': (.52, .58, .60),
    'records cabinet': (.50, .59, .63),
}


def scene(seed, *, classic_look=False):
    world = disaster_scene('disaster-rough', seed)
    world = re.sub(r'title "[^\n]+"', 'title "Quadruped-SAR / Research station"', world, count=1)
    # Equipment sits beyond the perimeter so its presentation silhouette
    # does not change the rover's clearance or the on-board RGB observations.
    furnishings = box('records cabinet', 3.86, 3.25, .26, .28, .65, .52)
    furnishings += box('service cabinet', -3.83, -1.65, .20, .28, .52, .40)
    world = world.replace('DEF SDUOG_A', furnishings + 'DEF SDUOG_A', 1)
    for name, color in ROOM_PALETTE.items():
        shade = ' '.join(map(str, color))
        pattern = rf'(name "{re.escape(name)}"[^\n]*\n\s*appearance PBRAppearance \{{ baseColor )[^\n}}]+?(?= roughness)'
        world = re.sub(pattern, lambda m: m[1] + shade, world, count=1)
    if classic_look:
        return world

    view = viewpoint((7.3, -8.8, 11.8), (.02, .95, .2), .90, exposure=1.28)
    return spectator_layer(world, 'ResearchStationDecor', view)


def spectator_layer(world, decor_proto, viewpoint):
    # Only the spectator viewpoint and the extra render layer differ.
    decor_import = f'EXTERNPROTO "../protos/{decor_proto}.proto"\n'
    world = world.replace('WorldInfo {', decor_import + 'WorldInfo {', 1)
    world = re.sub(r'Viewpoint \{[^}]+\}', viewpoint, world, count=1)
    sensors = []

    def name_sensor(match):
        name = f'SHOWCASE_SENSOR_{len(sensors)}'
        sensors.append(f'"{name}"')
        return f'DEF {name} {match[0]}'

    world = re.sub(r'\b(?:Camera|Lidar) \{', name_sensor, world)
    return world + f'''
DEF SHOWCASE_DECOR {decor_proto} {{ }}
Robot {{
  name "research station display"
  supervisor TRUE
  controller "showcase_view"
  controllerArgs [ {' '.join(sensors)} ]
}}
'''
