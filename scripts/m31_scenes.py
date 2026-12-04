"""Physical mobility fixtures. Only the test observer receives their scoring dimensions."""
from dataclasses import dataclass
import math
import random
import re

from m24_scenes import BASE, box, rosbot, spawn, victim
from scene_view import frame_scene

LEG, WHEEL = 'sduog-a', 'rosbot-c'
LANES = {LEG: -1.2, WHEEL: 1.2}
START = -1.3
EDGE = -.1
RIDGE_HEIGHT = .085
RIDGE_WIDTH = .11
RIDGE_PASSAGE = .55


@dataclass(frozen=True)
class Trial:
    kind: str
    value: float = 0.
    goal: float = 1.65
    speed: float = .18
    seconds: float = 30.
    entry_ramp: float = 0.


TRIALS = {
    'flat': Trial('flat'),
    'creep-05': Trial('flat', goal=-.85, speed=.05, seconds=18.),
    'creep-08': Trial('flat', goal=-.60, speed=.08, seconds=18.),
    'turn': Trial('turn', value=math.pi/2, speed=0., seconds=15.),
    'step-15': Trial('step', .015),
    'step-25': Trial('step', .025),
    'step-35': Trial('step', .035),
    'stairs-15': Trial('stairs', .015),
    'stairs-25': Trial('stairs', .025),
    'ramp-10': Trial('ramp', 10),
    'ramp-20': Trial('ramp', 20),
    'rubble': Trial('rubble', .035),
    'ridge': Trial('ridge', RIDGE_HEIGHT),
    'ridge-ramp': Trial('ridge', RIDGE_HEIGHT, entry_ramp=.50),
    'skill-step-25': Trial('step', .025, goal=.95, seconds=126.),
    'skill-step-35': Trial('step', .035, goal=.95, seconds=58.),
    'skill-step-45': Trial('step', .045, goal=.95, seconds=58.),
    'skill-stairs-25': Trial('stairs', .025, goal=1.58, seconds=63.),
    'skill-rubble': Trial('rubble', .035, goal=1.58, seconds=58.),
    'skill-tunnel': Trial('tunnel', .274, goal=1.16, seconds=115.),
    'skill-tunnel-low': Trial('tunnel', .215, goal=1.16, seconds=36.),
}


def deck(name, y, start, finish, height, width=1.68):
    return box(name, .5*(start+finish), y, height*.5, finish-start, width, height)


def slope(name, y, start, length, height, width):
    angle = math.atan2(height, length)
    return f'''Solid {{
  name "{name}"
  translation {start+length*.5-math.sin(angle)*.02} {y} {height*.5-math.cos(angle)*.02}
  rotation 0 1 0 {-angle}
  children [ Shape {{ appearance PBRAppearance {{ baseColor .54 .57 .60 roughness 1 }}
    geometry DEF SLOPE Box {{ size {length/math.cos(angle)} {width} .04 }} }} ]
  boundingObject USE SLOPE
}}
'''


def ridge_geometry(y, label, entry=0.):
    start = -.30
    ribs = slope(f'{label} eased entry', y, start, entry, RIDGE_HEIGHT, RIDGE_WIDTH) if entry else ''
    ribs += deck(f'{label} central rib', y, start+entry, 1.16, RIDGE_HEIGHT, RIDGE_WIDTH)
    for i, side in enumerate((-1,1)):
        ribs += box(f'{label} side wall {i}', .43, y+side*(RIDGE_PASSAGE/2+.04),
                    .40, 1.52, .08, .80)
    return ribs


def rubble_stones(seed, max_height):
    rng = random.Random(seed)
    for row in range(9):
        for col in range(6):
            size = rng.uniform(.075,.15)
            height = rng.uniform(.009,max_height)
            x = -.12+row*.15+rng.uniform(-.023,.023)
            y = -.55+col*.22+rng.uniform(-.04,.04)
            yield f"stone {row}-{col}",x,y,height,size


def terrain(trial, y, seed, label):
    if trial.kind == 'tunnel':
        return box(f'{label} ceiling', .30, y, trial.value+.04, .80, .91, .08)
    if trial.kind == 'step':
        return deck(label, y, EDGE, 2.45, trial.value)
    if trial.kind == 'stairs':
        return ''.join(deck(f'{label} tread {k}', y, EDGE+k*.28,
                           EDGE+(k+1)*.28 if k<3 else 2.45, trial.value*(k+1))
                       for k in range(4))
    if trial.kind == 'ramp':
        angle = math.radians(trial.value)
        length = 1.10
        height = length*math.tan(angle)
        profile = slope(f'{label} slope',y,EDGE,length,height,1.68)
        return profile+deck(f'{label} upper landing',y,EDGE+length,2.45,height)
    if trial.kind == 'rubble':
        return ''.join(box(f'{label} {name}',x,y+offset,height*.5,size,size,height)
                       for name,x,offset,height,size in rubble_stones(seed,trial.value))
    if trial.kind == 'ridge':
        return ridge_geometry(y,label,trial.entry_ramp)
    return ''


def scene(case, seed):
    trial = TRIALS[case]
    base = BASE.read_text()
    header = base[:base.index('Floor {')]
    header = header.replace('EXTERNPROTO "../protos/Sduog.proto"',
        'EXTERNPROTO "../protos/Sduog.proto"\nEXTERNPROTO "../protos/SarRosbot.proto"')
    header = re.sub(r'randomSeed \d+',f'randomSeed {seed}',header,count=1)
    header = header.replace('Dual SDUog / M2',f'Mobility / {case}')
    header = frame_scene(header, (-3.5, -5.1, 5.2), (.2, 0, .08), 1.02)
    a = base[base.index('DEF SDUOG_A'):base.index('DEF SDUOG_B')]
    if case.startswith('skill-'):
        from m33_scenes import terrain_sensors
        a = terrain_sensors(a)
    body = 'Floor { size 9 7 appearance PBRAppearance { baseColor .76 .80 .83 roughness 1 } }\n'
    for robot, y in LANES.items():
        body += terrain(trial,y,seed,robot)
    offset={43:.023,44:-.023}.get(seed,0.) if trial.kind=='ridge' else 0.
    heading=offset
    body += spawn(a,START,LANES[LEG]+offset,heading)+rosbot(START,LANES[WHEEL]+offset,heading)
    return header+body+'Robot { name "mobility observer" supervisor TRUE controller "terrain_supervisor" }\n'


def rescue_course(seed, entry=0.):
    base=BASE.read_text()
    first, second=base.index('DEF SDUOG_A'),base.index('DEF SDUOG_B')
    header=scene('flat',seed).split('Floor {',1)[0]
    header=header.replace('Mobility / flat','M3.1 / rib rescue')
    header=frame_scene(header, (-3.8, -6.4, 9.0), (0, 0, .15), 1.05)
    observer=base.index('Robot {\n  name "M2 observer"')
    a,b=(re.sub(r"channel 2[12]","channel 73",block) for block in (base[first:second],base[second:observer]))
    wheel=rosbot(-1.44,-1.72,-2.96)
    def dense_lidar(block):
        return re.sub(r'numberOfLayers 3\s+verticalFieldOfView [0-9.]+',
                      'numberOfLayers 11 verticalFieldOfView 0.84',block)
    body='Floor { size 10 5.8 appearance PBRAppearance { baseColor .76 .8 .83 roughness 1 } }\n'
    body+='DirectionalLight { direction 0.6 0.2 -1 intensity 0.6 ambientIntensity 0.55 }\n'
    for name,x,y,sx,sy in (('north',0,2.66,9.4,.12),('south',0,-2.66,9.4,.12),
                          ('west',-4.65,0,.12,5.32),('east',4.65,0,.12,5.32)):
        body+=box(name,x,y,.55,sx,sy,1.1)
    body+=ridge_geometry(0,'rescue',entry)
    for side in (-1,1):
        body+=box(f'partition {side}',.43,side*1.48,.525,1.52,2.26,1.05)
    body+=victim('flat marker',-3.28,-1.85)+victim('north marker',-1.94,2.01)+victim('beyond rib',3.30,0.)
    body+=dense_lidar(spawn(a,START,0,0)+spawn(b,-3.82,1.36,.24)+wheel)
    return header+body+'Robot { name "mission observer" supervisor TRUE controller "mission_supervisor" }\n'
