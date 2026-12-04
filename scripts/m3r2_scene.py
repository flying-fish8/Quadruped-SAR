"""An open heterogeneous rescue course split by a measured 25 mm riser."""
import re

from m24_scenes import BASE, box, rosbot, spawn, victim
from m33_scenes import terrain_sensors
from scene_view import frame_scene


def scene(seed):
    source=BASE.read_text()
    header=source[:source.index('Floor {')]
    header=header.replace('EXTERNPROTO "../protos/Sduog.proto"',
        'EXTERNPROTO "../protos/Sduog.proto"\nEXTERNPROTO "../protos/SarRosbot.proto"')
    header=re.sub(r'randomSeed \d+',f'randomSeed {seed}',header,count=1)
    header=header.replace('Dual SDUog / M2','M3.R.2 / active step heterogeneous rescue')
    header=frame_scene(header, (-3.3, -5.2, 7.2), (.15, 0, .15), 1.04)
    leg=source[source.index('DEF SDUOG_A'):source.index('DEF SDUOG_B')]
    leg=terrain_sensors(re.sub(r'channel 2[12]','channel 73',leg))
    leg=re.sub(r'numberOfLayers 3\s+verticalFieldOfView [0-9.]+',
               'numberOfLayers 11 verticalFieldOfView 0.84',leg)
    wheel=re.sub(r'numberOfLayers 3\s+verticalFieldOfView [0-9.]+',
                 'numberOfLayers 11 verticalFieldOfView 0.72',
                 rosbot(-2.82,-.78,-.31))
    wheel=wheel.replace('missionDevices [','''missionDevices [
    Lidar { name "skill range" translation .177 0 .14
      horizontalResolution 104 fieldOfView 1.60 numberOfLayers 23 verticalFieldOfView .82
      minRange .07 maxRange 2.0 noise .00015 }''',1)
    leg=spawn(leg,-.93 if seed%2 else -.91,.52 if seed%2 else .57,.02 if seed%2 else 0.)
    # Only the independent evaluator uses the deck DEF and its physical bounds.
    arena=[
        'Floor { size 8 5 appearance PBRAppearance { baseColor .76 .8 .83 roughness 1 } }\n',
        'DirectionalLight { direction .55 .32 -1 intensity .7 ambientIntensity .50 }\n',
        box('south wall',.03,-1.83,.55,6.9,.12,1.1),
        box('north wall',.03,1.83,.55,6.9,.12,1.1),
        box('west wall',-3.45,0,.55,.12,3.66,1.1),
        box('east wall',3.51,0,.55,.12,3.66,1.1),
        'DEF ACTIVE_DECK '+box('25 mm step deck',1.73,0,.0125,3.56,3.54,.025),
        victim('flat marker',-1.49,-.94),
        victim('deck marker',2.48,.56,.875),
    ]
    return header+''.join(arena)+leg+wheel+'Robot { name "step rescue observer" supervisor TRUE controller "mission_supervisor" }\n'
