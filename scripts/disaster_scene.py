"""Generate the three-robot disaster course and its physical variants."""
import re

from m24_scenes import BASE, box, rosbot, spawn, victim
from m31_scenes import deck, ridge_geometry, rubble_stones
from m33_scenes import terrain_sensors
from scene_view import frame_scene

ROOF_Y = -1.09
DECK_Y = 2.78


def scene(case, seed, *, include_rubble=True):
    source = BASE.read_text()
    first, second = source.index('DEF SDUOG_A'), source.index('DEF SDUOG_B')
    observer = source.index('Robot {\n  name "M2 observer"')
    header = source[:source.index('Floor {')]
    header = header.replace('EXTERNPROTO "../protos/Sduog.proto"',
                            'EXTERNPROTO "../protos/Sduog.proto"\nEXTERNPROTO "../protos/SarRosbot.proto"')
    header = re.sub(r'randomSeed \d+',f'randomSeed {seed}',header,count=1)
    header = header.replace('Dual SDUog / M2','Quadruped-SAR / integrated disaster')
    header = frame_scene(header, (-4.8, -8.4, 11), (.02, .95, .2), .98)

    def dense(robot, vertical):
        return re.sub(r'numberOfLayers 3\s+verticalFieldOfView [0-9.]+',
                      f'numberOfLayers 11 verticalFieldOfView {vertical}',robot)

    leg_a,leg_b = [terrain_sensors(dense(re.sub(r'channel 2[12]','channel 73',block),.84))
                   for block in (source[first:second],source[second:observer])]
    dx = -.055 if seed%2 else 0.
    dy = .06 if seed%2 else 0.
    recovery = case=='disaster-recovery'
    leg_a = spawn(leg_a,(-2.19 if recovery else -.91)+dx,
                  DECK_Y+(.15 if recovery else .52)+dy,.02 if seed%2 else 0.)
    leg_b = spawn(leg_b,-.86+dx,ROOF_Y+dy,.024 if seed%2 else 0.)
    wheel = dense(rosbot(-2.78,-.55,-2.6),.72).replace('missionDevices [','''missionDevices [
    Lidar { name "skill range" translation .177 0 .14
      horizontalResolution 104 fieldOfView 1.60 numberOfLayers 23 verticalFieldOfView .82
      minRange .07 maxRange 2.0 noise .00015 }''',1)

    arena = [
        'Floor { size 8 8 appearance PBRAppearance { baseColor .72 .76 .78 roughness 1 } }\n',
        'DirectionalLight { direction .55 .32 -1 intensity .7 ambientIntensity .50 }\n',
        box('south wall',.03,-2.58,.55,7.10,.12,1.1),
        box('north wall',.03,4.43,.55,7.10,.12,1.1),
        box('west wall',-3.48,.93,.55,.12,7.06,1.1),
        box('east wall',3.53,.93,.55,.12,7.06,1.1),
        box('south wing partition',.65,.40,.55,5.74,.12,1.1),
        'DEF DISASTER_DECK '+deck('25 mm step',DECK_Y,-.05,3.47,.025,3.30),
        'DEF DISASTER_ROOF '+box('274 mm ceiling',.30,ROOF_Y,.314,.80,1.70,.08),
        box('roof bypass south seal',.30,-2.28,.55,.8,.70,1.1),
        box('roof bypass north seal',.30,.08,.55,.8,.68,1.1),
        box('occluding baffle',1.8,ROOF_Y+.87,.5,.16,.82,1.),
        ridge_geometry(.77,'85 mm ridge',.50),
        victim('flat room marker',-3.01,-1.75),
        victim('deck room marker',2.48,DECK_Y+.53,.875),
        victim('low passage room marker',2.69,ROOF_Y+.73),
    ]
    if case=='disaster-rough':
        arena.extend((box('north wing partition',-.34,1.13,.55,3.1,.12,1.1),
                      box('ridge room side wall',2.34,1.74,.55,2.38,.12,1.1),
                      box('ridge room return',1.19,1.435,.55,.12,.61,1.1)))
        field = (1.52,ROOF_Y-.22)
        arena.append(victim('ridge room marker',2.71,.97))
    else:
        arena.append(box('north wing partition',.82,1.13,.55,5.41,.12,1.1))
        field = (1.92,ROOF_Y-1.12)
    if include_rubble:
        for name,x,y,height,size in rubble_stones(seed,.035):
            arena.append(box(f'debris {name}',field[0]+x,field[1]+.52*y,height*.5,size,size,height))

    return header+''.join(arena)+leg_a+leg_b+wheel+(
        '\nRobot { name "disaster observer" supervisor TRUE controller "mission_supervisor" }\n')
