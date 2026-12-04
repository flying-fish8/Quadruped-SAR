"""Pose-based acceptance of physical motion, independent of controller commands."""
import math


def evaluate(samples, phases):
    errors = []
    metrics = {}
    if not samples:
        return {"passed": False, "errors": ["No supervisor pose samples"], "metrics": {}}
    end = float(phases[-1]['end_s'])
    if samples[-1]['t'] < end - .1:
        errors.append('Simulation did not reach the sequence end')
    if not all(math.isfinite(s[k]) for s in samples for k in ('t', 'x', 'y', 'z', 'roll', 'pitch', 'yaw')):
        return {"passed": False, "errors": ['Nonfinite supervisor pose'], "metrics": {}}
    settled = [s for s in samples if s['t'] >= 2.0]
    if not settled:
        return {"passed": False, "errors": ['No settled pose samples'], "metrics": {}}
    metrics['max_tilt_rad'] = max(max(abs(s['roll']), abs(s['pitch'])) for s in settled)
    metrics['min_body_height_m'] = min(s['z'] for s in settled)
    metrics['max_body_height_m'] = max(s['z'] for s in settled)
    if metrics['max_tilt_rad'] > .5:
        errors.append('Roll or pitch exceeded 0.5 rad after settling')
    if not (.2 < metrics['min_body_height_m'] and metrics['max_body_height_m'] < .55):
        errors.append('Body height left the 0.20–0.55 m standing range')

    def near(t):
        return min(samples, key=lambda s: abs(s['t'] - t))

    start = 0.
    for phase in phases:
        finish = float(phase['end_s'])
        name = phase['phase']
        a = near(max(start, 2.0))
        b = near(finish - .04)
        if name == 'forward':
            dx, dy = b['x'] - a['x'], b['y'] - a['y']
            forward = dx * math.cos(a['yaw']) + dy * math.sin(a['yaw'])
            lateral = -dx * math.sin(a['yaw']) + dy * math.cos(a['yaw'])
            metrics['forward_distance_m'] = forward
            metrics['forward_lateral_drift_m'] = abs(lateral)
            if forward < .35:
                errors.append('Forward displacement below 0.35 m')
            if abs(lateral) > .25:
                errors.append('Forward lateral drift exceeded 0.25 m')
        elif name in ('turn_left', 'turn_right'):
            delta = b['yaw'] - a['yaw']  # already unwrapped by observer
            metrics[name + '_yaw_rad'] = delta
            if (delta if name == 'turn_left' else -delta) < .6:
                errors.append(name + ': wrong direction or less than 0.6 rad')
            translation = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
            metrics[name + '_translation_m'] = translation
            if translation > .3:
                errors.append(name + ': translation exceeded 0.30 m')
        elif name == 'stand' or name.startswith('stop'):
            # Allow 1 s for a locomotion-to-standing transition.
            window = [s for s in samples if max(start + 1., 2.) <= s['t'] < finish]
            if len(window) < 10:
                errors.append(name + ': insufficient samples')
            else:
                origin = window[0]
                drift = max(math.hypot(s['x'] - origin['x'], s['y'] - origin['y']) for s in window)
                yaw_drift = max(abs(s['yaw'] - origin['yaw']) for s in window)
                metrics[name + '_drift_m'] = drift
                metrics[name + '_yaw_drift_rad'] = yaw_drift
                if drift > .15:
                    errors.append(name + ': position drift exceeded 0.15 m')
                if yaw_drift > .25:
                    errors.append(name + ': yaw drift exceeded 0.25 rad')
        start = finish
    return {"passed": not errors, "errors": errors, "metrics": metrics}
