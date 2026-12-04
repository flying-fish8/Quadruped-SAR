"""Residual rear-foot balance with a progressively loaded posture reference."""
import math

import gymnasium as gym
import mujoco
import numpy as np

from training.low_gait import Chassis, DT, OBS_SIZE, SIDE, ik
from training.rear_guide import guide, RISE_TIME, HOLD_TIME, RETURN_TIME

CONTRACT = 'sduog.rear_balance.v1'
KP, KD, CAP = 70., 2.4, 24.
PITCH = 1.12
KNEES = ('RL_calf','RR_calf')
STAND = ik(np.full(4,-.012),SIDE*.0745,np.full(4,-.288))
BALANCED = np.tile([0.,-1.06,1.76],(4,1))
BALANCED[2:,1:] = [-1.50959,1.42319]


def smooth(u):
    u = np.clip(u,0.,1.)
    return u*u*(3.-2.*u)


def reference(progress, pitch, roll, rate):
    """Return the torque-compensated PD reference and desired pitch."""
    transfer = smooth(progress/.43)
    rise = smooth((progress-.34)/.66)
    x = np.full(4,-.012+.104*transfer)
    stance = ik(x,SIDE*.0745,np.full(4,-.288-.019*transfer)).reshape(4,3)
    pose = (1.-rise)*stance+rise*BALANCED
    demand = PITCH*rise
    target = pose
    # Approximate the vertical-load joint moments near the rear-foot pose.
    # Preserve a moderate ankle-to-COM correction around that pose.
    target[2:,1] += rise*(-.0683+np.clip(-1.25*(pitch-demand)+.024*rate,-.26,.26))
    target[2:,2] -= .1264*rise
    target[2:,0] += rise*(-.0211*SIDE[2:]+np.clip(.50*roll,-.095,.095))
    return target.ravel(), demand


def observation(angular, gravity, velocity, height, q, dq, previous, forces, progress, mode, com=0.):
    return np.concatenate((angular,gravity,[progress,mode,4.*com,(height-.31)*5.],
                           velocity,q-STAND,dq*.1,previous,
                           np.clip(forces/55.,0.,2.),[math.sin(math.pi*progress),
                           math.cos(math.pi*progress)])).astype(np.float32)


def pitch_up(plant):
    return math.atan2(plant.rotation[2,0],plant.rotation[0,0])


class RearBalanceEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, horizon=400, randomize=True, curriculum='mixed', guided=False):
        self.plant = Chassis()
        self.knees = [self.plant.model.body(name).id for name in KNEES]
        self.mass = self.plant.model.body_mass[self.plant.trunk]
        self.inertia = self.plant.model.body_inertia[self.plant.trunk].copy()
        self.horizon = horizon
        self.randomize = randomize
        self.curriculum = curriculum
        self.guided = guided
        self.action_space = gym.spaces.Box(-1.,1.,(12,),np.float32)
        self.observation_space = gym.spaces.Box(-np.inf,np.inf,(OBS_SIZE,),np.float32)
        self.transition_state = self.guide_initial_state() if guided else None

    def guide_initial_state(self):
        p=self.plant
        p.reset(STAND,.322)
        for _ in range(18):
            p.advance(STAND,KP,KD,CAP)
        for i in range(round(RISE_TIME/DT)):
            target,_=self.guided_reference(i*DT/RISE_TIME,1.)
            p.advance(target,KP,KD,CAP)
        return (p.data.qpos.copy(),p.data.qvel.copy())

    def com_ahead(self):
        p=self.plant
        return float(p.data.subtree_com[p.trunk,0]-np.mean(p.data.site_xpos[p.foot_sites][2:,0]))

    def guided_reference(self,progress,mode):
        p=self.plant
        return guide(progress,mode,pitch_up(p),math.atan2(p.rotation[2,1],p.rotation[2,2]),
                     -p.twist()[1][1],p.q,self.com_ahead())

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        opts = options or {}
        p = self.plant
        choice = opts.get('start', self.curriculum)
        if choice == 'mixed':
            choice = rng.choice(('hold','full','return'),p=[.47,.39,.14])
        self.choice = choice
        self.elapsed = 0.
        self.previous = np.zeros(12)
        self.peak_hold = self.hold_duration = 0.
        self.kp = KP*rng.uniform(.91,1.07) if self.randomize else KP
        self.speed_factor = rng.uniform(.91,1.07) if self.randomize else 1.
        mass_scale = rng.uniform(.95,1.05) if self.randomize else 1.
        p.model.body_mass[p.trunk] = self.mass*mass_scale
        p.model.body_inertia[p.trunk] = self.inertia*mass_scale
        p.model.geom_friction[p.floor,0] = rng.uniform(.79,1.17) if self.randomize else 1.
        mujoco.mj_setConst(p.model,p.data)
        if choice == 'full':
            p.reset(STAND,.322)
            for _ in range(35):
                p.advance(STAND,KP,KD,CAP)
        elif self.guided:
            p.reset(STAND,.322)
            p.data.qpos[:],p.data.qvel[:]=self.transition_state
            if self.randomize:
                p.data.qvel[4]+=rng.uniform(-.045,.045)
                p.data.qpos[p.qidx]+=rng.normal(0.,.006,12)
            mujoco.mj_forward(p.model,p.data)
        else:
            # Training initialization only. All full trials start on four feet.
            q = BALANCED.ravel().copy()
            angle = PITCH+(rng.uniform(-.065,.065) if self.randomize else 0.)
            if self.randomize:
                q += rng.normal(0.,.014,12)
            p.reset(q,.50)
            p.data.qpos[3:7] = (math.cos(angle/2),0.,-math.sin(angle/2),0.)
            mujoco.mj_forward(p.model,p.data)
            p.data.qpos[2] += .0269-min(p.data.site_xpos[p.foot_sites][2:,2])
            p.data.qvel[4] = rng.uniform(-.09,.09) if self.randomize else 0.
            mujoco.mj_forward(p.model,p.data)
        return self.observe(), {}

    def phase(self):
        t = self.elapsed*self.speed_factor
        if self.guided:
            if self.choice=='hold':
                return 1.,0.
            if self.choice=='return':
                return (1.-smooth((t-.38)/RETURN_TIME), -1. if t>.38 else 0.)
            if t < RISE_TIME:
                return t/RISE_TIME,1.
            if t < RISE_TIME+HOLD_TIME:
                return 1.,0.
            return 1.-smooth((t-RISE_TIME-HOLD_TIME)/RETURN_TIME),-1.
        if self.choice == 'hold':
            return 1.,0.
        if self.choice == 'return':
            return max(0.,1.-max(0.,t-.7)/2.9), -1. if t>.7 else 0.
        if t < 3.:
            return t/3., 1.
        if t < 4.7:
            return 1., 0.
        return max(0.,1.-(t-4.7)/2.9), -1.

    def observe(self):
        p = self.plant
        linear, angular = p.twist()
        progress,mode = self.phase()
        return observation(angular,-p.rotation[2],linear,p.height,p.q,p.dq,
                           self.previous,p.contacts()[0],progress,mode,self.com_ahead() if self.guided else 0.)

    def step(self, action):
        p = self.plant
        progress,mode = self.phase()
        _,angular = p.twist()
        roll = math.atan2(p.rotation[2,1],p.rotation[2,2])
        if self.guided:
            command,demand=self.guided_reference(progress,mode)
        else:
            command,demand = reference(progress,pitch_up(p),roll,-angular[1])
        action = np.clip(action,-1.,1.)
        amplitude = .13 if self.guided else .22+.30*abs(mode)*smooth(progress/.20)
        abnormal = p.advance(command+amplitude*action,self.kp,KD,CAP)
        angle = pitch_up(p)
        forces,_ = p.contacts()
        toe = p.data.site_xpos[p.foot_sites]
        knee_z = min(p.data.xpos[self.knees,2])
        linear, angular = p.twist()
        roll = math.atan2(p.rotation[2,1],p.rotation[2,2])
        lift = smooth((progress-.40)/.44)
        aft = min(forces[2:])>12.
        both = aft and max(forces[:2])<4. and min(toe[:2,2])>.09
        stable = both and 1.<angle<1.29 and abs(roll)<.2 and np.linalg.norm(angular)<.35 and np.linalg.norm(linear[:2])<.07
        self.hold_duration = self.hold_duration+DT if stable else 0.
        self.peak_hold = max(self.peak_hold,self.hold_duration)
        reward = (2.0*math.exp(-((angle-demand)/.27)**2)
                 +.60*math.exp(-11*roll**2-1.5*angular[2]**2)
                 +.90*math.exp(-.95*np.dot(angular,angular))
                 +.8*lift*both+.38*aft+.22*(1.-lift)*np.mean(forces[:2]>4.)
                 +.28*math.exp(-9*np.dot(linear,linear))
                 +.22*min(1.,self.hold_duration/.6)
                 -2.5*max(0.,.065-knee_z)-.50*abnormal
                 -.085*np.mean((p.torque/CAP)**2)-.12*np.mean((action-self.previous)**2)
                 -.025*np.mean(action**2))
        failed = bool(p.height<.16 or angle>1.43 or angle<-.53 or abs(roll)>.56 or abnormal>=9)
        if self.curriculum=='hold':
            reward += 1.8*both+1.5*math.exp(-((PITCH-angle)/.12)**2)+.8*stable
            failed |= self.elapsed>.48 and (not .92<angle<1.37 or max(forces[:2])>8.)
        self.previous = action
        self.elapsed += DT
        info = dict(t=self.elapsed,progress=progress,mode=mode,pitch_up=angle,roll=roll,height=p.height,
                    forces=forces,feet=int(sum(1<<i for i,f in enumerate(forces) if f>4.)),
                    front_z=float(min(toe[:2,2])),knee_z=knee_z,com_x=float(p.data.subtree_com[p.trunk,0]-np.mean(toe[2:,0])),
                    speed=float(np.linalg.norm(linear[:2])), spin=float(np.linalg.norm(angular)),
                    max_torque=float(np.max(abs(p.torque))),abnormal=abnormal,hold_s=self.peak_hold,fallen=failed)
        return self.observe(),float(reward)-(7. if failed else 0.),failed,self.elapsed+.00001>=self.horizon*DT,info
