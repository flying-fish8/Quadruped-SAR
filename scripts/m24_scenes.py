"""Fixtures for physical validation using the Small scene assets."""
import re

from m23_scenes import BASE, scene as dual_scene
from scene_view import frame_scene

TEAM = ("sduog-a", "sduog-b", "rosbot-c")
DISASTER_CASES = ("disaster", "disaster-rough", "disaster-recovery", "disaster-showcase", "disaster-quake")
SIDE_RECOVERY_CASES = ("recovery-side-single", "recovery-side-double")
CASES = ("wheel", "flat", "small", "dual", "terrain", "wide", "wide-dual", "narrow", "handoff", "step-probe", "ridge", "ridge-ramp",
         "recovery-open", "recovery-blocked", "active-step", *SIDE_RECOVERY_CASES, *DISASTER_CASES)
ENCOUNTERS = {
    "wide": {"sduog-a": (3.4, 0), "sduog-b": (3.4, 2.10), "rosbot-c": (-3.4, 0)},
    "wide-dual": {"sduog-a": (3.4, 0), "sduog-b": (-3.4, 0)},
    "narrow": {"sduog-a": (3.4, 0), "sduog-b": (-3.4, 0)},
    "step-probe": {"sduog-a": (2.0, 1.55), "rosbot-c": (2.0, -1.05)},
}


def members(case):
    if case == "active-step":
        return ("sduog-a", "rosbot-c")
    if case == "wheel":
        return ("rosbot-c",)
    if case == "dual":
        return TEAM[:2]
    return tuple(ENCOUNTERS[case]) if case in ENCOUNTERS else TEAM


def rosbot(x, y, yaw):
    return f'''DEF ROSBOT_C SarRosbot {{
  translation {x} {y} 0.004
  rotation 0 0 1 {yaw}
  name "rosbot-c"
  controller "sduog_rl"
  cameraSlot [
    Camera {{ translation 0.162 0 0.10 name "search camera" width 320 height 240 fieldOfView 1.3 near 0.05 }}
  ]
  lidarSlot [
    Lidar {{ translation 0 0 0.16 name "navigation lidar" horizontalResolution 270
      fieldOfView 6.283185307 numberOfLayers 3 verticalFieldOfView 0.45
      minRange 0.10 maxRange 6 noise 0.00015 }}
  ]
  missionDevices [
    InertialUnit {{ name "inertial unit" }}
    Gyro {{ name "gyro" }}
    Emitter {{ name "team tx" channel 73 }}
    Receiver {{ name "team rx" channel 73 }}
    Display {{ name "navigation display" width 720 height 470 }}
  ]
}}
'''


def spawn(block, x, y, yaw):
    block = re.sub(r"(?m)^  translation .*", f"  translation {x} {y} 0.39", block, count=1)
    return re.sub(r"(?m)^  rotation .*", f"  rotation 0 0 1 {yaw}", block, count=1)


def box(name, x, y, z, sx, sy, sz):
    return f'''SolidBox {{ name "{name}" translation {x} {y} {z} size {sx} {sy} {sz}
      appearance PBRAppearance {{ baseColor 0.55 0.58 0.64 roughness 1 metalness 0 }} }}
'''


def victim(name, x, y, z=.85):
    return f'Victim {{ name "{name}" translation {x} {y} {z} }}\n'


def deck():
    return '''StraightStairs {
  name "two low M1 treads" translation 1.20 0 0.001
  stepSize 0.30 5.76 0.012 stepRise 0.015 nSteps 2 stringerWidth 0.005
  leftRail [] rightRail []
}
''' + box("raised deck", 3.15, 0, .015, 3.0, 5.76, .03)


def scene(case, seed, *, classic_look=False):
    if case == 'disaster-showcase':
        from showcase_scene import scene as showcase_scene
        return showcase_scene(seed, classic_look=classic_look)
    if case == 'disaster-quake':
        from quake_scene import scene as quake_scene
        return quake_scene(seed)
    if case in DISASTER_CASES:
        from disaster_scene import scene as disaster_scene
        return disaster_scene(case, seed)
    if case=="active-step":
        from m3r2_scene import scene as active_step_scene
        return active_step_scene(seed)
    if case in ("recovery-open", "recovery-blocked", *SIDE_RECOVERY_CASES):
        from m33_scenes import recovery_scene
        return recovery_scene(case, seed)
    if case in ("ridge","ridge-ramp"):
        from m31_scenes import rescue_course
        return rescue_course(seed,.50 if case=="ridge-ramp" else 0.)
    if case in ("wide-dual", "narrow"):
        text=dual_scene("coop", "wide" if case=="wide-dual" else "narrow", seed)
        return re.sub(r"channel 2[12]", "channel 73", text)
    text = re.sub(r"randomSeed \d+", f"randomSeed {seed}", BASE.read_text(), count=1)
    text = text.replace('EXTERNPROTO "../protos/Sduog.proto"', 'EXTERNPROTO "../protos/Sduog.proto"\nEXTERNPROTO "../protos/SarRosbot.proto"')
    text = text.replace("Dual SDUog / M2", f"Heterogeneous / M2.4 / {case}")
    first = text.index("DEF SDUOG_A")
    second = text.index("DEF SDUOG_B")
    observer = text.index('Robot {\n  name "M2 observer"')
    a, b = (re.sub(r"channel 2[12]", "channel 73", block)
            for block in (text[first:second], text[second:observer]))
    monitor = 'Robot { name "M2.4 observer" supervisor TRUE controller "mission_supervisor" }\n'
    if case in ("small", "dual"):
        extra = rosbot(-4.1, 0.15, -0.8) if case=="small" else ""
        return text[:first] + a + b + extra + monitor + text[text.index("DEF BAFFLE_1"):]
    header = frame_scene(text[:text.index("Floor {")], (3.1, -6.6, 9.8), (0, 0, .15), 1.19)
    arena = [
        'Floor { size 10 7 appearance PBRAppearance { baseColor 0.76 0.80 0.83 } }\n',
        'DirectionalLight { direction 0.6 0.2 -1 intensity 0.6 ambientIntensity 0.55 }\n',
        box("south wall", 0, -2.94, .55, 9.4, .12, 1.1),
        box("north wall", 0, 2.94, .55, 9.4, .12, 1.1),
        box("west wall", -4.65, 0, .55, .12, 5.9, 1.1),
        box("east wall", 4.65, 0, .55, .12, 5.9, 1.1),
    ]
    if case == "wide":
        a = spawn(a, -2.6, 0, 0)
        b = spawn(b, -2.4, 2.1, 0)
        return header + "".join(arena) + a + b + rosbot(2.6, 0, 3.14159265) + monitor
    if case == "step-probe":
        arena.append(box("vertical 3 cm test deck", 2.85, 0, .015, 3.6, 5.76, .03))
        return (header + "".join(arena) + spawn(a, -.8, .55, .343)
                + rosbot(-.8, -2.05, .343) + monitor)
    if case == "handoff":
        arena.append(victim("handoff marker", .45, .25))
        a = spawn(a, -1.35, .25, 0)
        b = spawn(b, -3.05, -1.6, -2.05)
        wheel = rosbot(2.8, .25, .40)
    elif case == "terrain":
        arena.extend((deck(),
                      box("view baffle", 2.85, 0, .415, .23, 1.40, .83),
                      victim("flat marker", -2.5, -1.6),
                      victim("deck marker", 3.8, 1.55, .88)))
        a = spawn(a, -.8, 1.35, 0)
        b = spawn(b, -3.25, 1.5, 0.04)
        wheel = rosbot(.10, -1.24, -2.52)
    elif case == "wheel":
        arena.extend((box("wheel search baffle", .75, .55, .45, .56, 1.7, .9),
                      victim("wheel west marker", -1.3, -1.5),
                      victim("wheel east marker", 3.0, .8)))
        a = b = ""
        wheel = rosbot(-3.3, .35, -.60)
    else:
        arena.extend((box("search baffle", .15, .45, .45, .56, 1.65, .9),
                      victim("west marker", -2.4, -1.65),
                      victim("east marker", 3.25, .65),
                      victim("north marker", -.95, 2.0)))
        a = spawn(a, -3.3, .1, -.99)
        b = spawn(b, 2.6, -1.35, 1.24)
        wheel = rosbot(1.6, 1.9, -2.79)
    return header + "".join(arena) + a + b + wheel + monitor
