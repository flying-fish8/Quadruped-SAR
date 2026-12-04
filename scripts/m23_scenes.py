"""Matched physical fixtures. The observation supervisor never supplies planner data."""
from pathlib import Path
import re
from scene_view import frame_scene

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "worlds/SAR_small_team.wbt"
LIMIT = 360.0
OUTAGE = (11.0, 17.0)
FAULT_AT = 3.5


def scene(mode, case=None, seed=42, swap=False, handoff=False):
    text = re.sub(r"randomSeed \d+",f"randomSeed {seed}",BASE.read_text(),count=1)
    first = text.index("DEF SDUOG_A")
    second = text.index("DEF SDUOG_B")
    observer = text.index('Robot {\n  name "M2 observer"')
    end = text.index("DEF BAFFLE_1")
    a, b = text[first:second], text[second:observer]
    monitor = 'Robot { name "M2.3 observer" supervisor TRUE controller "mission_supervisor" }\n'
    if swap:
        def pose(block):
            return re.search(r"(?m)^  translation .*\n  rotation .*",block).group()
        a_pose,b_pose=pose(a),pose(b)
        a,b=a.replace(a_pose,b_pose,1),b.replace(b_pose,a_pose,1)
    if not case and not handoff:
        return text[:first] + a + ("" if mode == "rescue" else b) + monitor + text[end:]

    def spawn(block, x, yaw, y=0):
        block = re.sub(r"(?m)^  translation .*", f"  translation {x} {y} 0.39", block, count=1)
        return re.sub(r"(?m)^  rotation .*", f"  rotation 0 0 1 {yaw}", block, count=1)

    walls = [((0,-2.3,.55),(10,.12,1.1)), ((0,2.3,.55),(10,.12,1.1)),
             ((-4.65,0,.55),(.12,4.6,1.1)), ((4.65,0,.55),(.12,4.6,1.1))]
    if case == "narrow":
        walls.extend([((0,-1.52,.55),(3.2,1.5,1.1)), ((0,1.52,.55),(3.2,1.5,1.1))])
    material=' appearance PBRAppearance { baseColor 0.55 0.58 0.64 roughness 1 metalness 0 }' if handoff else ''
    geometry = "\n".join(
        f'SolidBox {{ translation {" ".join(map(str,p))} size {" ".join(map(str,size))} name "barrier {i}"{material} }}'
        for i,(p,size) in enumerate(walls))
    if handoff:
        a = spawn(a,-1.35,0,.25)
        b = spawn(b,2.8,3.141592653589793,.25)
        marker = ('DirectionalLight { direction 0.6 0.2 -1 intensity 0.8 ambientIntensity 0.7 }\n'
                  'Victim { name "handoff marker" translation 0.45 0.25 0.85 }\n')
    else:
        a,b=spawn(a,-2.6,0),spawn(b,2.6,3.141592653589793)
        marker=""
    header = frame_scene(text[:text.index("Floor {")], (2, -5.8, 9), (0, 0, .12), 1.17)
    return header + '''
Floor { size 10 5 appearance PBRAppearance { baseColor 0.76 0.80 0.83 } }
''' + geometry + "\n" + marker + a + b + monitor
