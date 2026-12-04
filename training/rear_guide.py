"""Contact-informed geometric reference for the guided rear-balance curriculum."""
import math
import numpy as np

from training.low_gait import SIDE, ik

CONTRACT = 'sduog.rear_balance.v2'
RISE_TIME = 2.16987386739
HOLD_TIME = .99474
RETURN_TIME = 2.81425
PARAMETERS = (1.67732872208,1.04413961616,1.12573425123,.03713222862,.02728278234,
              .03888713487,.41900886295,.04157748447,.34852716876,.02134178401,
              .32843892972,.55826361231,-.08036488818,.03786272402)


def smooth(u):
    u = np.clip(u,0.,1.)
    return u*u*(3.-2.*u)


def guide(progress, mode, pitch, roll, rate, joints, com_ahead):
    pre,onset,ramp,x_pre,x_top,rise_clearance,z_early,rear_x,k_pitch,d_pitch,load,com_gain,hold_gain,lead = PARAMETERS
    frame = progress*RISE_TIME
    lean = smooth(frame/pre)
    rise = smooth((frame-onset)/ramp)
    returning = mode < 0.
    front = smooth((frame-onset+lead-(.14 if returning else 0.))/(ramp*.82))
    demand = .12*lean+rise
    z = .316+rise_clearance*lean+.195*math.sin(demand)*(z_early+(1.-z_early)*rise)
    body_x = .207*(1.-lean)+x_pre*lean+(x_top-x_pre)*rise
    if returning:
        pulse = math.sin(math.pi*progress)**2
        body_x += .13618*pulse-.01020*np.clip(pitch-demand,-.026,.026)
        z += .06436*pulse
    transfer = smooth((frame-onset+.10)/.55)
    tilt = demand+np.clip(k_pitch*(demand-pitch)+d_pitch*rate,-.22,.22)*transfer
    aft = -body_x+rear_x*rise+com_gain*np.clip(com_ahead,-.07,.07)*transfer
    x = np.array([.391-body_x,.391-body_x,aft,aft])
    down = .028-z
    c,s = math.cos(tilt),math.sin(tilt)
    q = ik(c*x+s*down-np.array([.1955,.1955,-.1955,-.1955]),
           SIDE*.0745,-s*x+c*down).reshape(4,3)
    q[:2,1:] = (1.-front)*q[:2,1:]+front*np.array([-1.26,2.45])
    q[2:,0] -= .01543*rise*np.clip(10.*math.sin(roll)*math.cos(pitch),-1.,1.)
    q[2:,1] += rise*np.clip(hold_gain*(pitch-demand),-.22,.22)
    absolute = joints.reshape(4,3)[2:,1]+pitch
    calf_moment = .197*np.sin(absolute+joints.reshape(4,3)[2:,2])
    force = load*(28.+25.*rise)/70.
    q[2:,1] -= force*(.211*np.sin(absolute)+calf_moment)
    q[2:,2] -= force*calf_moment
    return q.ravel(), demand
