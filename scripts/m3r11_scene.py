"""A flat two-room rescue fixture with a single 274 mm connection."""
from pathlib import Path
from m24_scenes import box, victim
from m33_scenes import terrain_sensors
from scene_view import viewpoint

ROOT=Path(__file__).resolve().parents[1]
ROOF={'xmin':-.10,'xmax':.70,'yhalf':.85,'height':.274}


def scene(seed):
    base=(ROOT/'worlds/SAR_small_rescue.wbt').read_text()
    robot=base.split('DEF SDUOG Sduog {',1)[1].split('\nRobot {',1)[0]
    robot=terrain_sensors('DEF SDUOG Sduog {'+robot)
    if seed%2:
        start,heading='-.92 -.055 .39',.024
    else:
        start,heading='-.84 0 .39',0
    robot=robot.replace('  translation 1.2 4.0 0.39',f'  translation {start}\n  rotation 0 0 1 {heading}',1)
    first=ROOF['xmin']
    last=ROOF['xmax']
    half=ROOF['yhalf']
    return f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/Sduog.proto"
EXTERNPROTO "../protos/Victim.proto"
EXTERNPROTO "../vendor/webots/projects/objects/solids/protos/SolidBox.proto"
EXTERNPROTO "../vendor/webots/projects/objects/floors/protos/Floor.proto"
WorldInfo {{
  basicTimeStep 2
  coordinateSystem "ENU"
  randomSeed {seed}
  title "Quadruped-SAR / low passage rescue"
}}
{viewpoint((-4.2, -5.4, 7.1), (.15, 0, .15), 1.04)}
Background {{ skyColor [0.18 0.22 0.29] }}
DirectionalLight {{ direction .45 .3 -1 intensity .78 ambientIntensity .55 }}
Floor {{ size 8.3 4 appearance PBRAppearance {{ baseColor .69 .73 .77 roughness 1 }} }}
''' + box('west wall',-3.43,0,.55,.12,2.9,1.1) + box('east wall',3.72,0,.55,.12,2.9,1.1) + \
    box('south wall',.14,-1.43,.55,7.15,.12,1.1) + box('north wall',.14,1.43,.55,7.15,.12,1.1) + \
    ''.join(box(f'partition {side}',.30,side*(half+1.4)/2,.55,.80,1.42-half,1.1)
            for side in (-1,1)) + \
    box('274 mm overhead',.5*(first+last),0,ROOF['height']+.04,last-first,2*half,.08) + \
    box('occluding baffle',1.8,.87,.5,.16,.82,1.) + victim('far room marker',2.69,.73) + robot + \
    '\nRobot { name "low passage observer" supervisor TRUE controller "rescue_supervisor" }\n'
