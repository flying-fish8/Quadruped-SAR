"""Measure terrain crossings without writing to the robots or their maps."""
import math


def dimensions(supervisor, name):
    node = supervisor.getFromDef(name)
    pos = node.getPosition()
    half = [x*.5 for x in node.getField('size').getSFVec3f()]
    return pos, half


def events_between(events, start, finish):
    began = None
    for event in events:
        if event['event'] == start:
            began = float(event['time'])
        elif event['event'] == finish and began is not None:
            yield began, float(event['time'])
            began = None


class DisasterTrial:
    def __init__(self, supervisor, robots, wheel, require_rib=False):
        self.roof, self.roof_half = dimensions(supervisor,'DISASTER_ROOF')
        self.deck, self.deck_half = dimensions(supervisor,'DISASTER_DECK')
        self.feet = {name:[node.getFromProtoDef(f'SKILL_{leg}_FOOT') for leg in ('FL','FR','RL','RR')]
                     for name,node in robots.items() if name not in wheel}
        if any(not all(feet) for feet in self.feet.values()):
            raise RuntimeError('Disaster scoring requires physical feet')
        self.per_robot = {}
        self.require_rib = require_rib

    def sample(self, name, row, rotation, contacts):
        x,y,z = (row[k] for k in ('x','y','z'))
        rx,ry,rz = self.roof
        hx,hy,hz = self.roof_half
        extent = [sum(abs(v)*length for v,length in zip(rotation[i:i+3],(.1405,.097,.0465)))
                  for i in (0,3,6)]
        on_roof = abs(x-rx)<hx+extent[0] and abs(y-ry)<hy+extent[1]
        low_envelope = (abs(y-ry)<hy-.19 and rx-hx-1.05<=x<=rx+hx+1.05
                        and max(abs(row['roll']),abs(row['pitch']))<.35 and .145<=z<.27)
        row.update(ceiling_contacts=sum(abs(c.point[0]-rx)<=hx+.004 and abs(c.point[1]-ry)<=hy+.004
                                       and c.point[2]>=rz-hz-.005 for c in contacts),
                   roof_overlap=on_roof and z+extent[2]>rz-hz+.001 if name in self.feet else False,
                   low_envelope=low_envelope if name in self.feet else False)
        if name not in self.feet:
            return
        feet = [foot.getPosition() for foot in self.feet[name]]
        dx,dy,dz = self.deck
        wx,wy,wz = self.deck_half
        row['rear_deck_support'] = all(dx-wx+.014<toe[0]<dx+wx and abs(toe[1]-dy)<wy
                                       and toe[2]>dz+wz+.018
                                       and any(math.dist(c.point,toe)<.04 for c in contacts)
                                       for toe in feet[2:])
        row['nonfoot_contact'] = any(all(math.dist(c.point,toe)>=.041 for toe in feet) for c in contacts)

    def crossings(self, name, rows, events, ordinary, errors):
        result = dict(passage=[], step=[], rib_crossed=False,
                      ceiling_contacts=sum(r['ceiling_contacts'] for r in rows),
                      roof_overlap=sum(r['roof_overlap'] for r in rows))
        self.per_robot[name] = result
        if result['ceiling_contacts'] or result['roof_overlap']:
            errors.append(name+': roof collision or trunk overlap')
        if name not in self.feet:
            return ordinary

        rx,ry,_ = self.roof
        hx,hy,_ = self.roof_half
        allowed = set()
        for start,end in events_between(events,'observed_low_roof','terrain_passed'):
            window = [r for r in rows if start-.1<=r['t']<=end+.1]
            if not window:
                continue
            direction = 1 if window[-1]['x']>window[0]['x'] else -1
            under = next((r for r in window if abs(r['x']-rx)<hx-.03 and abs(r['y']-ry)<hy-.19
                          and r['low_envelope']),None)
            stood = next((r for r in window if under and r['t']>under['t']
                           and direction*(r['x']-rx)>hx+.30 and r['z']>.274),None)
            hit = any(r['nonfoot_contact'] or r['ceiling_contacts'] or r['roof_overlap'] for r in window)
            if (under and stood and not hit and direction*(window[0]['x']-rx)<-hx):
                allowed.update(r['t'] for r in window if r['low_envelope'] and
                               -hx-1.05<=direction*(r['x']-rx)<=hx+.64)
                result['passage'].append(dict(start_s=start,under_s=under['t'],stood_s=stood['t'],
                                              end_s=end,direction=direction))
            else:
                errors.append(name+': missing independent evidence for logged passage')
        for start,end in events_between(events,'active_step_policy','active_step_passed'):
            window = [r for r in rows if start<=r['t']<=end]
            support = next((r for r in window if r['rear_deck_support']),None)
            if support and not any(r['nonfoot_contact'] for r in window):
                result['step'].append(dict(start_s=start,rear_support_s=support['t'],end_s=end))
        # The rib's flanks are also admissible foot support. Check the continuous
        # body path through its independently observed physical width.
        entrance = 0
        for r in rows:
            if abs(r['y']-.77)<.19 and -.35<=r['x']<=1.22 and abs(math.sin(r['yaw']))<.5:
                if r['x']<-.19:
                    result['rib_crossed'] |= entrance==1
                    entrance = -1
                if r['x']>1.06:
                    result['rib_crossed'] |= entrance==-1
                    entrance = 1
            else:
                entrance = 0
        return [r for r in ordinary if r['t'] not in allowed]

    def report(self, events, errors):
        step = any(r['step'] for r in self.per_robot.values())
        passage = any(r['passage'] for r in self.per_robot.values())
        if not step:
            errors.append('No independently measured active-step passage in the disaster mission')
        if not passage:
            errors.append('No independently measured learned low passage in the disaster mission')
        if self.require_rib and not any(r['rib_crossed'] for r in self.per_robot.values()):
            errors.append('No independently measured traversal of the advanced ridge route')
        counters = ('route_missing','route_abandoned','motion_recovery','team_goal_stalled',
                    'target_lost','frontier','frontier_observed_from_standoff','deferred_work_recheck',
                    'handoff_offer','handoff_accept','recovery_envelope_wait',
                    'clue_reobservation','yield_clue_corridor','surface_reobserved','wall_sweep_guard',
                    'wall_local_rejoin','wall_local_replan','wall_ridge_handoff','frontier_approach_exhausted')
        return dict(robots=self.per_robot, routing={name:{key:sum(e['event']==key for e in rows)
                                                       for key in counters} for name,rows in events.items()})
