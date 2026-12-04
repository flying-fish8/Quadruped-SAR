"""Residual gait on randomized rigid steps, stairs and stone patches."""
import math
import xml.etree.ElementTree as ET

import gymnasium as gym
import mujoco
import numpy as np

from training.low_gait import (Chassis, DT, FREQUENCY, KP, OBS_SIZE, PHASE_OFFSETS, SCALE,
                               SIDE, SWING, ik, plant_xml)

DEPTH=.224
HEIGHT=.233


def training_plant(kind, rise, rng, randomize):
    scene=ET.fromstring(plant_xml())
    world=scene.find('worldbody')
    if kind in ('step','stairs'):
        heights=[rise] if kind=='step' else [rise*i for i in (1,2,3,4)]
        geometry=[]
        for i,h in enumerate(heights):
            left=i*.28
            right=left+.28 if i+1<len(heights) else 2.45
            geometry.append(((left+right)/2,0.,h,(right-left)/2,.84))
    else:
        geometry=[]
        for i in range(36):
            x=.07+(i//6)*.16
            y=(i%6-2.5)*.20
            h=rng.uniform(.008,rise) if randomize else rise*(.5+.12*(i%4))
            geometry.append((x,y,h,rng.uniform(.036,.064),rng.uniform(.042,.073)))
    for i,(x,y,h,hx,hy) in enumerate(geometry):
        ET.SubElement(world,'geom',name=f'obstacle{i}',type='box',pos=f'{x} {y} {h/2}',
                      size=f'{hx} {hy} {h/2}',contype='1',conaffinity='2',priority='1')
    return ET.tostring(scene,encoding='unicode')


def reference(cycle, speed, turn, rise):
    phase=(cycle+PHASE_OFFSETS)%1.
    swing=phase<SWING
    u=np.where(swing,phase/SWING,(phase-SWING)/(1.-SWING))
    half_stride=np.clip(speed-turn*SIDE*.1253,0.,.24)*(1.-SWING)/(2.*FREQUENCY)
    x=-.012+np.where(swing,-1.,1.)*half_stride*np.cos(math.pi*u)
    amplitude=(.080+.55*rise)*np.clip(speed/.105,0.,1.)
    lift=np.where(swing,amplitude*np.sin(math.pi*u)**2,0.)
    return ik(x,SIDE*.0745,-np.maximum(.127,DEPTH-lift)),swing,lift


NOMINAL=reference(0.,0.,0.,0.)[0]


class ActiveStepEnv(gym.Env):
    metadata={'render_modes': []}

    def __init__(self,horizon=360,randomize=True,speed_min=.12,speed_max=.20,terrain='mixed'):
        self.horizon=horizon
        self.randomize=randomize
        self.speed_min=speed_min
        self.speed_max=speed_max
        self.action_space=gym.spaces.Box(-1.,1.,(12,),np.float32)
        self.observation_space=gym.spaces.Box(-np.inf,np.inf,(OBS_SIZE,),np.float32)
        self.terrain=terrain
        if terrain not in ('step','stairs','rubble','mixed'):
            raise ValueError('Unknown training terrain')

    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        options=options or {}
        rng=self.np_random
        self.kind=options.get('terrain',self.terrain)
        if self.kind=='mixed':
            self.kind=rng.choice(['step','stairs','rubble'],p=[.70,.20,.10])
        self.rise=options.get('rise',float(rng.uniform(.020,.037)) if self.randomize else .025)
        requested=options.get('speed',float(rng.uniform(self.speed_min,self.speed_max)))
        self.command=np.array([requested,0.,0.])
        self.phase=0.
        self.step_number=0
        self.previous=np.zeros(12)
        self.floor=0.
        self.kp=KP*(rng.uniform(.94,1.07) if self.randomize else 1.)
        p=self.chassis=Chassis(training_plant(self.kind,self.rise,rng,self.randomize))
        p.ground_geoms.update(i for i in range(p.model.ngeom) if p.model.geom(i).name.startswith('obstacle'))
        friction=rng.uniform(.76,1.18) if self.randomize else 1.
        for g in p.ground_geoms:
            p.model.geom_friction[g,0]=friction
        scale=rng.uniform(.95,1.05) if self.randomize else 1.
        p.model.body_mass[p.trunk]*=scale
        p.model.body_inertia[p.trunk]*=scale
        mujoco.mj_setConst(p.model,p.data)
        heading=rng.uniform(-.08,.08) if self.randomize else 0.
        p.reset(NOMINAL+rng.normal(0.,.012 if self.randomize else 0.,12),.260,yaw=heading)
        p.data.qpos[0]=-rng.uniform(.43,.63) if self.randomize else -.51
        mujoco.mj_forward(p.model,p.data)
        for _ in range(20):
            p.advance(NOMINAL,self.kp)
        self.start=p.data.qpos[:2].copy()
        return self.observation(), {}

    def observation(self):
        p=self.chassis
        linear,angular=p.twist()
        support=p.contacts()[0]>5
        obs=np.concatenate((angular,-p.rotation[2],self.command,
            [(p.height-self.floor-HEIGHT)*5.],linear,p.q-NOMINAL,p.dq*.1,
            self.previous,support,[math.sin(math.tau*self.phase),math.cos(math.tau*self.phase)]))
        obs[7]=self.rise*10
        return obs.astype(np.float32)

    def step(self, action):
        p=self.chassis
        action=np.clip(action,-1.,1.)
        forward=self.command[0]*min(1.,(self.step_number+1)/16.)
        nominal,swing,lift=reference(self.phase,forward,self.command[2],self.rise)
        feet_before=p.data.site_xpos[p.foot_sites].copy()
        abnormal=p.advance(nominal+SCALE*action,self.kp)
        feet=p.data.site_xpos[p.foot_sites]
        support=p.contacts()[0]>5
        if support.any():
            ground=float(np.median(feet[support,2]-.028))
            self.floor=.65*self.floor+.35*ground
        local_height=float(p.height-self.floor)
        linear,angular=p.twist()
        yaw=math.atan2(p.rotation[1,0],p.rotation[0,0])
        lateral=float(p.data.qpos[1]-self.start[1])
        self.command[2]=np.clip(-1.6*yaw-1.8*lateral,-.35,.35)
        slip=float(np.sum(np.linalg.norm((feet-feet_before)[:,:2],axis=1)*support))
        tilt=1.-p.rotation[2,2]
        margin=np.maximum(0.,.10-np.minimum(p.q-p.lower,p.upper-p.q))
        swing_score=np.exp(-((feet[swing,2]-self.floor-.027-lift[swing])/.041)**2).mean() if swing.any() else 1.
        reward=(2.1*math.exp(-((p.data.qvel[0]-forward)/.083)**2)
                +.7*math.exp(-(local_height-HEIGHT)**2/.038**2)
                +.95*math.exp(-(yaw/.18)**2-(lateral/.105)**2)
                +.47*math.exp(-10*tilt-1.2*angular[2]**2)
                +.33*np.mean(support[~swing])+.29*swing_score
                -.48*(np.count_nonzero(support)<2)-8.*slip-.29*abnormal
                -.15*np.mean((p.torque/20.)**2)-.08*np.mean((action-self.previous)**2)-1.2*np.mean(margin))
        self.step_number+=1
        self.phase=(self.phase+DT*FREQUENCY)%1.
        self.previous=action
        failed=bool(tilt>.24 or not .139<local_height<.32 or abnormal>=4)
        info=dict(x=float(p.data.qpos[0]-self.start[0]),y=lateral,height=float(p.height),
                  height_relative=local_height,vx=float(linear[0]),yaw=yaw,
                  roll=math.atan2(p.rotation[2,1],p.rotation[2,2]),pitch=math.asin(-p.rotation[2,0]),
                  feet=int(sum(1<<i for i,flag in enumerate(support) if flag)), abnormal=abnormal,
                  torque=float(np.max(np.abs(p.torque))),fallen=failed,
                  top=float(p.height+np.abs(p.rotation[2])@np.array([.1405,.097,.0465])),
                  rear_foot_x=float(min(feet[2:,0])),terrain=self.kind)
        return self.observation(),float(reward)-(5. if failed else 0.),failed,self.step_number>=self.horizon,info
