"""Physical disturbances and skill-specific test geometry."""
from m24_scenes import SIDE_RECOVERY_CASES, box, scene, spawn


def terrain_sensors(block):
    devices = '''
    Lidar { name "skill range" translation .177 0 -.073
      horizontalResolution 104 fieldOfView 1.60 numberOfLayers 23 verticalFieldOfView .82
      minRange .07 maxRange 2.0 noise .00015 }
    DistanceSensor { name "roof fore" translation .204 0 .053
      rotation 0 1 0 -1.57079632679 lookupTable [ 0 0 0, 1 1 0 ] }
    DistanceSensor { name "roof aft" translation -.208 0 .053
      rotation 0 1 0 -1.57079632679 lookupTable [ 0 0 0, 1 1 0 ] }
    '''
    return block.replace('sensors [','sensors ['+devices.rstrip(),1)


def recovery_scene(case, seed):
    if case == 'recovery-open':
        source = scene('flat', seed).replace('translation -2.4 -1.65 0.85','translation -2.45 -2.15 0.85')
        a, b = source.index('DEF SDUOG_A'), source.index('DEF SDUOG_B')
        return source[:a]+spawn(source[a:b],-2.95,.40,-.8)+source[b:]
    base = scene('handoff', seed)
    if case in SIDE_RECOVERY_CASES:
        base += 'DEF SIDE_WALL_NORTH '+box('side recovery one-sided wall', -1.35, 1.06, .50, 2.5, .10, 1.)
        if case == 'recovery-side-double':
            base += 'DEF SIDE_WALL_SOUTH '+box('side recovery second wall', -1.35, -.41, .50, 2.5, .10, 1.)
        return base
    # A nearby wall occupies the possible shoulder sweep. The physical impulse
    # leans the robot away from this wall so a wall strike cannot earn a pass.
    return (base + box('recovery bay north wall', -1.6, .87, .50, 2.35, .10, 1.)
            + box('recovery bay south wall', -1.25, -.69, .50, 1.10, .10, 1.))
