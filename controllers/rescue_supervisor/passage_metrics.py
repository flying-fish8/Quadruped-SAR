"""Independent passage scoring for the dedicated low-clearance rescue fixture."""
import math


class PassageMetrics:
    def __init__(self, roof):
        self.roof=roof
        self.lowered_at=None
        self.under_at=None
        self.stood_at=None
        self.restored_pose=None
        self.max_top=0.
        self.min_z=math.inf
        self.ceiling_contacts=0
        self.marginal_samples=0

    def sample(self,t,x,y,z,roll,pitch,rotation,contacts):
        roof=self.roof
        low_envelope=(roof['xmin']-1.05<=x<=roof['xmax']+.64 and
                      abs(y)<roof['yhalf']-.19 and
                      max(abs(roll),abs(pitch))<.35 and .145<=z<.27)
        # Project the model's trunk bounding box onto the vertical world axis.
        extent=tuple(sum(abs(u)*v for u,v in zip(rotation[i:i+3],(.1405,.097,.0465)))
                     for i in (0,3,6))
        top=z+extent[2]
        if t>2 and low_envelope:
            if x<roof['xmin']-.19 and z<.235 and self.lowered_at is None:
                self.lowered_at=t
            if self.lowered_at and roof['xmin']+.03<x<roof['xmax']-.03 and self.under_at is None:
                self.under_at=t
            if self.under_at:
                self.min_z=min(self.min_z,z)
        overlaps=(roof['xmin']-extent[0]<x<roof['xmax']+extent[0] and abs(y)<roof['yhalf']+extent[1])
        if t>2 and overlaps:
            self.max_top=max(self.max_top,top)
            self.marginal_samples+=top>roof['height']+.001
        if self.under_at and x>roof['xmax']+.30 and z>.274 and self.stood_at is None:
            self.stood_at=t
            self.restored_pose=(x,y)
        self.ceiling_contacts+=sum(roof['xmin']-.004<=c.point[0]<=roof['xmax']+.004 and
                                  abs(c.point[1])<=roof['yhalf']+.004 and
                                  c.point[2]>=roof['height']-.005 for c in contacts)
        return low_envelope

    def report(self, pose, confirmed):
        errors=[]
        if not (self.lowered_at and self.under_at and self.stood_at):
            errors.append('Independent lowering, passage and stand sequence missing')
        if self.ceiling_contacts or self.marginal_samples:
            errors.append('Roof contact or measured trunk overlap')
        if self.restored_pose and math.dist(pose,self.restored_pose)<.25:
            errors.append('Physical task travel after standing not observed')
        if not confirmed or not self.stood_at or any(v['time']<=self.stood_at for v in confirmed.values()):
            errors.append('Victim confirmation after passage missing')
        return {'lowered_at_s':self.lowered_at,'under_at_s':self.under_at,'stood_at_s':self.stood_at,
                'max_trunk_top_near_roof_m':self.max_top,'min_height_m':None if self.min_z==math.inf else self.min_z,
                'ceiling_contact_samples':self.ceiling_contacts,'trunk_overlap_samples':self.marginal_samples,
                'errors':errors}
