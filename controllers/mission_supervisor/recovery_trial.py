"""Apply a physical torque pulse and audit a bounded recovery interval."""
import math
import ctypes

from controller.wb import wb


# In the installed R2025a Python bindings Node.addTorque dispatches to add_force.
# Use the actual torque API so the fixture has no prescribed linear force.
apply_torque = wb.wb_supervisor_node_add_torque
apply_torque.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_bool]
apply_torque.restype = None


class RecoveryTrial:
    def __init__(self, case, supervisor=None):
        self.side = case in ('recovery-side-single', 'recovery-side-double')
        self.blocked = case in ('recovery-blocked', 'recovery-side-double')
        self.start = None
        self.tilt_seen = False
        self.peak_roll = 0.
        self.peak_tilt = 0.
        self.lowest = 9.
        self.pulse_steps = 0
        self.pulse_end = None
        self.pulse_released = False
        self.side_decision = None
        self.side_holds = []
        self.side_still = False
        self.walls = []
        if self.side:
            for name in ('SIDE_WALL_NORTH','SIDE_WALL_SOUTH'):
                wall = supervisor.getFromDef(name)
                if wall:
                    size = wall.getField('size').getSFVec3f()
                    self.walls.append((wall.getPosition(),size))

    def disturb(self, t, robot, mission):
        matrix = robot.getOrientation()
        roll = math.atan2(matrix[7], matrix[8])
        if self.start is None:
            if not mission or not 3.7 <= t <= 27.:
                return
            if self.blocked and mission.get('state') != 'approaching':
                return
            if not self.blocked and mission.get('state') not in ('approaching', 'exploring', 'aligning'):
                return
            self.start = t
        self.peak_roll = max(self.peak_roll, abs(roll))
        pitch = math.asin(max(-1.,min(1.,-matrix[6])))
        self.peak_tilt = max(self.peak_tilt,abs(roll),abs(pitch))
        self.lowest=min(self.lowest,robot.getPosition()[2])
        if self.side:
            # Start a roll with a bounded torque pulse, braking angular momentum
            # before it turns into a supine fall. No disturbance during righting.
            velocity = robot.getVelocity()
            angular = velocity[3:]
            elapsed = t-self.start
            settled = (elapsed>.47 and abs(roll+1.86)<.06 and
                       math.hypot(*angular)<.39 and math.hypot(*velocity[:3])<.069)
            if elapsed>=1.35 or settled or mission.get('state') in ('self_righting','unavailable'):
                self.pulse_released = True
            if not self.pulse_released:
                rate = sum(matrix[i*3]*angular[i] for i in range(3))
                strength = min(44.,max(-44.,64.*(-1.86-roll)-14.*rate))
                apply_torque(robot._ref, (ctypes.c_double*3)(strength,0.,0.), True)
                self.pulse_steps += 1
                self.pulse_end = t
            else:
                side_still = (1.10 < abs(roll) < 2.08 and abs(pitch)<.26 and
                              math.hypot(*angular)<.40 and math.hypot(*velocity[:3])<.07)
                if side_still:
                    if self.side_still:
                        self.side_holds[-1][1] = t
                    else:
                        self.side_holds.append([t,t])
                self.side_still = side_still
            return
        if abs(roll) >= .91:
            self.tilt_seen = True
        if not self.tilt_seen and t-self.start < .32:
            apply_torque(robot._ref, (ctypes.c_double*3)(44.,0.,0.), True)
            self.pulse_steps += 1

    def evaluation_window(self, events, rows, errors):
        by_type = {}
        for event in events:
            if event['event'].startswith('skill_'):
                by_type.setdefault(event['event'], float(event['time']))
        tipped = self.start is not None and self.peak_tilt>=.55 and self.lowest<.18
        if not tipped or 'skill_fall_assessment' not in by_type:
            if self.side:
                self.side_decision = dict(qualification='tip_not_detected' if tipped else 'no_physical_tip',
                                          directional_result='not_exercised',pulse_end_s=self.pulse_end)
            errors.append('Physical tip was not detected on board' if tipped else 'Fixture did not produce a physical tip')
            return []
        end = self.start+13.
        side_errors = len(errors)
        if self.side:
            evidence = 'skill_side_sweep_blocked' if self.blocked else 'skill_side_sweep'
            decision_time = by_type.get(evidence)
            first_action = min(by_type.get('skill_self_righting',end),by_type.get('skill_unavailable',end))
            holds = [(start,min(last,first_action+.004)) for start,last in self.side_holds if start<first_action]
            longest = max((last-start for start,last in holds),default=0.)
            qualified_at = next((start+.22 for start,last in holds if last-start >= .22-1e-6),None)
            qualified = qualified_at is not None
            self.side_decision = dict(qualification='qualified' if qualified else 'pose_not_qualified',
                                      first_qualified_s=qualified_at,pulse_end_s=self.pulse_end,
                                      longest_unassisted_side_s=longest,
                                      directional_event=evidence if decision_time is not None else None,
                                      recovered_gait_s=by_type.get('skill_gait'),
                                      stopped_unavailable_s=by_type.get('skill_unavailable'))
            if not qualified:
                errors.append('Fixture did not establish an unassisted settled side pose before the decision')
            elif decision_time is None:
                errors.append('Settled side pose did not produce the expected directional decision')
            if decision_time is not None:
                if self.pulse_end is None or decision_time-self.pulse_end<.20:
                    errors.append('Directional decision overlapped the settling interval after the disturbance')
                decision = min(rows,key=lambda row:abs(row['t']-decision_time))
                if not 1.10 < abs(decision['roll']) < 2.08 or abs(decision['pitch']) >= .26:
                    errors.append('Independently measured posture was not side-lying at the decision')
                distances = [math.hypot(max(0.,abs(decision['x']-p[0])-size[0]/2),
                                        max(0.,abs(decision['y']-p[1])-size[1]/2)) for p,size in self.walls]
                self.side_decision.update(time_s=decision['t'],roll_rad=decision['roll'],
                                          pitch_rad=decision['pitch'],wall_distances_m=distances)
                if len(distances)!=(2 if self.blocked else 1) or any(distance>=.86 for distance in distances):
                    errors.append('Expected physical wall inside the old circular recovery envelope')
        if self.blocked:
            if 'skill_unavailable' not in by_type or 'skill_self_righting' in by_type:
                errors.append('Constrained recovery was not safely rejected')
            stopped = [row for row in rows if row['t'] >= end]
            if not stopped or max(math.dist((row['x'],row['y']), (stopped[0]['x'],stopped[0]['y']))
                                  for row in stopped)>.08:
                errors.append('Unavailable robot moved after settling')
            elif max(abs(math.remainder(row['roll']-stopped[0]['roll'],2*math.pi))
                     for row in stopped)>.16:
                errors.append('Unavailable robot continued rolling after settling')
        elif not self.side or qualified:
            returned = by_type.get('skill_gait')
            if returned is None or returned > end or 'skill_self_righting' not in by_type:
                errors.append('Did not recover through the RL handoff')
            else:
                end = returned
                later = [row for row in rows if row['t'] >= returned]
                if not later or max(math.dist((row['x'],row['y']), (later[0]['x'],later[0]['y']))
                                    for row in later)<.35:
                    errors.append('Did not resume measured travel after recovery')
        if self.side:
            self.side_decision['directional_result'] = (
                'not_exercised' if not qualified else 'failed' if len(errors)>side_errors else 'passed')
        return [row for row in rows if self.start<=row['t']<=end or
                (self.blocked and row['t']>end)]
