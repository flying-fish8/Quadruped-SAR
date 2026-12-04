"""Spectator camera framing for generated Webots worlds."""
import math
import re


def viewpoint(eye, target, fov, *, exposure=None):
    # The Webots Viewpoint uses local +X as forward and +Z as up.
    dx, dy, dz = (t - e for e, t in zip(eye, target))
    yaw = math.atan2(dy, dx) / 2
    pitch = math.atan2(dz, math.hypot(dx, dy)) / 2
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    # Quaternion for yaw about world Z followed by pitch about local -Y.
    axis = (sy * sp, -cy * sp, sy * cp)
    length = math.hypot(*axis)
    angle = 2 * math.atan2(length, cy * cp)
    unit = tuple(value / length for value in axis) if length else (0., 0., 1.)
    orientation = ' '.join(f'{value:.9f}' for value in (*unit, angle))
    position = ' '.join(f'{value:g}' for value in eye)
    lighting = f'  exposure {exposure:g}\n' if exposure is not None else ''
    return (f'Viewpoint {{\n  orientation {orientation}\n  position {position}\n'
            f'  fieldOfView {fov:g}\n{lighting}}}')


def frame_scene(world, eye, target, fov):
    return re.sub(r'Viewpoint \{[^}]+\}', viewpoint(eye, target, fov), world, count=1)
