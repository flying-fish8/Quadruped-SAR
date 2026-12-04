"""Flat-floor SDUog residual locomotion with the deployment observation contract."""
from functools import lru_cache
import math

import gymnasium as gym
import mujoco
import numpy as np

from training.model import JOINTS, LEGS, model_xml

OBS_SIZE = 55
STEP = .002
DECIMATION = 10
DT = STEP * DECIMATION
HEIGHT = .225
FREQUENCY = 2.
SWING = .40
SCALE = .16
KP, KD, LIMIT = 60., .9, 20.
NEUTRAL = np.tile([0., -.8, 1.6], 4)
CALF = np.array([.200, .197, .197, .197])
SIDE = np.array([1., -1., 1., -1.])
PHASE_OFFSETS = np.array([0., .5, .5, 0.])
PASSAGE_HEIGHT = .193


def ik(x, y, z):
    offset = SIDE*.0745
    down = np.sqrt(np.maximum(1e-8,y*y+z*z-offset*offset))
    knee = np.arccos(np.clip((x*x+down*down-.211**2-CALF**2)/(2*.211*CALF),-1.,1.))
    hip = np.arctan2(y,-z)-np.arctan2(offset,down)
    thigh = np.arctan2(x,down)-np.arctan2(CALF*np.sin(knee),.211+CALF*np.cos(knee))
    return np.column_stack((hip,thigh,knee)).ravel()


def reference(cycle, forward, turn=0., passage=False):
    phase = (cycle+PHASE_OFFSETS)%1.
    swing = phase<SWING
    u = np.where(swing,phase/SWING,(phase-SWING)/(1-SWING))
    speed = forward-turn*SIDE*.1253 if passage else forward
    half_stride = np.clip(speed,0.,.25 if passage else .22)*(1.-SWING)/(2.*FREQUENCY)
    x = -.012+np.where(swing,-1.,1.)*half_stride*np.cos(math.pi*u)
    depth, lift_height = (.180,.056) if passage else (.205,.073)
    lift = lift_height * np.clip(forward/.13,0.,1.) * swing*np.sin(math.pi*u)**2
    return ik(x, SIDE*.0745,-depth+lift), swing, lift


NOMINAL = reference(0.,0.)[0]
PASSAGE_NOMINAL = reference(0.,0.,passage=True)[0]


@lru_cache(maxsize=1)
def plant_xml():
    return model_xml()


class Chassis:
    def __init__(self, xml=None):
        self.model = mujoco.MjModel.from_xml_string(xml if xml is not None else plant_xml())
        self.data = mujoco.MjData(self.model)
        self.joints = np.array([self.model.joint(name).id for name in JOINTS])
        self.qidx = self.model.jnt_qposadr[self.joints]
        self.didx = self.model.jnt_dofadr[self.joints]
        limits = self.model.jnt_range[self.joints]
        self.lower, self.upper = limits[:,0]+.01, limits[:,1]-.01
        self.floor = self.model.geom('floor').id
        self.ground_geoms = {self.floor}
        self.foot_sites = [self.model.site(leg+'_foot_site').id for leg in LEGS]
        self.foot_geoms = {}
        for i,(leg,suffix) in enumerate(zip(LEGS,('lf','rf','lh','rh'))):
            for name in (leg+'_foot_collision','touch_sensor_'+suffix+'_collision'):
                self.foot_geoms[self.model.geom(name).id]=i
        self.trunk = self.model.body('trunk').id
        self.torque = np.zeros(12)
        self._force = np.zeros(6)

    @property
    def q(self):
        return self.data.qpos[self.qidx]

    @property
    def dq(self):
        return self.data.qvel[self.didx]

    @property
    def rotation(self):
        return self.data.xmat[self.trunk].reshape(3,3)

    @property
    def height(self):
        return self.data.qpos[2]

    def twist(self):
        # Free-joint translational velocity is world-frame; gyro uses body frame.
        return self.rotation.T@self.data.qvel[:3], self.data.qvel[3:6]

    def reset(self, q, z, *, yaw=0.):
        mujoco.mj_resetData(self.model,self.data)
        self.data.qpos[2]=z
        self.data.qpos[3:7]=(math.cos(yaw/2),0,0,math.sin(yaw/2))
        self.data.qpos[self.qidx]=q
        self.torque.fill(0.)
        mujoco.mj_forward(self.model,self.data)

    def contacts(self):
        feet = np.zeros(4)
        abnormal = 0
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            a,b=contact.geom
            if a in self.ground_geoms:
                other=b
            elif b in self.ground_geoms:
                other=a
            else:
                continue
            mujoco.mj_contactForce(self.model,self.data,i,self._force)
            if other in self.foot_geoms:
                feet[self.foot_geoms[other]]+=max(0.,self._force[0])
            elif self._force[0]>2:
                abnormal+=1
        return feet, abnormal

    def advance(self, target, kp=KP, kd=KD, cap=LIMIT):
        target=np.clip(target,self.lower,self.upper)
        abnormal=0
        for _ in range(DECIMATION):
            self.torque=np.clip(kp*(target-self.q)-kd*self.dq,-cap,cap)
            self.data.ctrl[:]=self.torque
            mujoco.mj_step(self.model,self.data)
            abnormal+=self.contacts()[1]
        return abnormal


class LowGaitEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, horizon=300, randomize=True, speed_min=.11, speed_max=.19, profile='flat'):
        self.chassis=Chassis()
        self.horizon=horizon
        self.randomize=randomize
        self.speed_min=speed_min
        self.speed_max=speed_max
        if profile not in ('flat','passage'):
            raise ValueError('Unknown low-gait profile')
        self.passage=profile=='passage'
        self.nominal=PASSAGE_NOMINAL if self.passage else NOMINAL
        self.height=PASSAGE_HEIGHT if self.passage else HEIGHT
        self.trunk_mass=self.chassis.model.body_mass[self.chassis.trunk]
        self.trunk_inertia=self.chassis.model.body_inertia[self.chassis.trunk].copy()
        self.action_space=gym.spaces.Box(-1.,1.,(12,),np.float32)
        self.observation_space=gym.spaces.Box(-np.inf,np.inf,(OBS_SIZE,),np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        p=self.chassis
        rng=self.np_random
        speed=(options or {}).get('speed',rng.uniform(self.speed_min,self.speed_max))
        self.command=np.array([speed,0.,0.])
        self.step_number=0
        self.previous=np.zeros(12)
        self.phase=0.
        self.kp=KP
        p.model.geom_friction[p.floor,0]=rng.uniform(.70 if self.passage else .8,1.2) if self.randomize else 1.
        heading=0.
        if self.passage and self.randomize:
            scale=rng.uniform(.94,1.06)
            p.model.body_mass[p.trunk]=self.trunk_mass*scale
            p.model.body_inertia[p.trunk]=self.trunk_inertia*scale
            mujoco.mj_setConst(p.model,p.data)
            self.kp*=rng.uniform(.92,1.08)
            heading=rng.uniform(-.12,.12)
        p.reset(self.nominal+rng.normal(0.,.012 if self.randomize else 0.,12),
                .211 if self.passage else .234,yaw=heading)
        for _ in range(20):
            p.advance(self.nominal,self.kp)
        self.start=p.data.qpos[:2].copy()
        return self.observation(), {}

    def observation(self):
        p=self.chassis
        linear, angular=p.twist()
        feet,_=p.contacts()
        obs=np.concatenate((angular,-p.rotation[2],self.command,
             [(p.height-self.height)*5.],linear,p.q-self.nominal,p.dq*.1,
             self.previous,feet>5,[math.sin(math.tau*self.phase),math.cos(math.tau*self.phase)]))
        return obs.astype(np.float32)

    def step(self, action):
        p=self.chassis
        action=np.clip(action,-1.,1.)
        forward=self.command[0]*min(1.,(self.step_number+1)/16.)
        nominal,swing,lift=reference(self.phase,forward,self.command[2],self.passage)
        feet_before=p.data.site_xpos[p.foot_sites].copy()
        abnormal=p.advance(nominal+SCALE*action,self.kp)
        feet,_=p.contacts()
        forces=feet>5
        linear,angular=p.twist()
        direction=max(0.,p.rotation[0,0])
        diff=p.data.site_xpos[p.foot_sites]-feet_before
        slip=float(np.sum(np.linalg.norm(diff[:,:2],axis=1)*forces))
        flight_penalty=float(np.count_nonzero(forces)<2)
        target_height=np.where(swing,lift,.0)+.027
        foot_height=p.data.site_xpos[p.foot_sites,2]
        stance_match=np.mean(forces[~swing])
        swing_clear=np.mean(np.exp(-((foot_height[swing]-target_height[swing])/.028)**2)) if swing.any() else 1.
        limit_error=np.maximum(0.,.10-np.minimum(p.q-p.lower,p.upper-p.q))
        tilt=1.-p.rotation[2,2]
        reward=(1.8*math.exp(-((linear[0]-forward)/.12)**2-(linear[1]/.09)**2)
                +.65*math.exp(-((p.height-self.height)/.034)**2)
                +.55*math.exp(-8*tilt-1.5*angular[2]**2)*direction
                +.35*stance_match+.25*swing_clear-.42*flight_penalty-9*slip
                -.15*np.mean((p.torque/LIMIT)**2)-.08*np.mean((action-self.previous)**2)
                -1.3*np.mean(limit_error)-.22*abnormal)
        yaw=math.atan2(p.rotation[1,0],p.rotation[0,0])
        top=p.height+np.abs(p.rotation[2])@np.array([.1405,.097,.0465])
        if self.passage:
            world_vx=p.data.qvel[0]
            lateral=p.data.qpos[1]-self.start[1]
            reward+= (1.3*math.exp(-((world_vx-forward)/.062)**2)
                      +1.15*math.exp(-(yaw/.16)**2-(lateral/.085)**2)
                      +.40*math.exp(-((angular[2]-self.command[2])/.36)**2)
                      -65*max(0.,top-.253))
            self.command[2]=np.clip(-1.6*yaw-1.8*lateral,-.35,.35)
        self.previous=action
        self.step_number+=1
        self.phase=(self.phase+DT*FREQUENCY)%1.
        fallen=bool(tilt>.24 or p.height<.135 or p.height>.32 or abnormal>=4)
        data=dict(x=float(p.data.qpos[0]-self.start[0]), y=float(p.data.qpos[1]-self.start[1]),
                  height=float(p.height), vx=float(linear[0]), yaw=yaw, top=float(top),
                  roll=math.atan2(p.rotation[2,1],p.rotation[2,2]), pitch=math.asin(-p.rotation[2,0]),
                  feet=int(sum(1<<i for i,b in enumerate(forces) if b)), abnormal=abnormal,
                  torque=float(np.max(np.abs(p.torque))), fallen=fallen)
        return self.observation(),float(reward)-(4. if fallen else 0.),fallen,self.step_number>=self.horizon,data
