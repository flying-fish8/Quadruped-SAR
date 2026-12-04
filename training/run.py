"""Reproducible CPU PPO, exported-policy evaluation and cross-simulator checks."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import mujoco
import numpy as np
import onnx
import onnxruntime as ort
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv
import torch

from training.low_gait import (Chassis, DT, LowGaitEnv, NEUTRAL, OBS_SIZE, plant_xml)
from training.model import JOINTS, LEGS, PROTO, ROOT
from training.active_step import ActiveStepEnv, training_plant
from training.rear_balance import CONTRACT as REAR_CONTRACT, RearBalanceEnv
from training.rear_guide import CONTRACT as GUIDED_REAR_CONTRACT

CONTRACT = 'sduog.low_gait.v1'
PASSAGE_CONTRACT = 'sduog.low_gait.v2'
STEP_CONTRACT = 'sduog.active_step.v1'
COURSE = ROOT/'controllers/sduog_rl/models/policy.onnx'


def session(path):
    options=ort.SessionOptions()
    options.intra_op_num_threads=1
    options.inter_op_num_threads=1
    return ort.InferenceSession(str(path),options,providers=['CPUExecutionProvider'])


def write_json(path, data):
    path.write_text(json.dumps(data,indent=2)+'\n')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(rows):
    after=rows[min(25,len(rows)//4):]
    mask=[r['feet'] for r in after]
    switches={
        name:sum(bool(a&(1<<i))!=bool(b&(1<<i)) for a,b in zip(mask,mask[1:]))
        for i,name in enumerate(LEGS)
    }
    return dict(steps=len(rows),duration_s=round(len(rows)*DT,3),distance_x_m=rows[-1]['x'],
                drift_y_m=rows[-1]['y'],mean_velocity_m_s=float(np.mean([r['vx'] for r in after])),
                mean_height_m=float(np.mean([r['height'] for r in after])),
                min_height_m=min(r['height'] for r in after), max_height_m=max(r['height'] for r in after),
                max_tilt_rad=max(max(abs(r['roll']),abs(r['pitch'])) for r in rows),
                final_yaw_rad=rows[-1]['yaw'],foot_contact_transitions=switches,
                diagonal_samples={str(n):mask.count(n) for n in (6,9)}, abnormal=sum(r['abnormal'] for r in rows),
                max_torque_nm=max(r['torque'] for r in rows),
                max_projected_trunk_top_m=max(r['top'] for r in after),fallen=rows[-1]['fallen'])


def evaluate_rear(path, out, seeds, randomize, starts=('full','hold','return'),guided=False):
    policy=session(path) if path else None
    env=RearBalanceEnv(randomize=randomize,guided=guided)
    out.mkdir(parents=True,exist_ok=True)
    reports=[]
    for start in starts:
        for seed in seeds:
            obs,_=env.reset(seed=seed,options={'start':start})
            rows=[]
            for _ in range(env.horizon):
                action=policy.run(None,{'low_observation':obs[None]})[0][0] if policy else np.zeros(12)
                obs,reward,done,limit,info=env.step(action)
                forces=info.pop('forces')
                rows.append(dict(info,reward=reward,**dict(zip(('fl_n','fr_n','rl_n','rr_n'),forces))))
                if done or limit:
                    break
            with (out/f'{start}-{seed}.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            final=rows[-1]
            safe=not final['fallen'] and not any(row['abnormal'] for row in rows)
            recovered=final['feet']==15 and final['spin']<.4 and final['height']>.25 and abs(final['pitch_up'])<.25
            reports.append(dict(start=start,seed=seed,randomize=randomize,safe=safe,
                stable_rear_s=final['hold_s'],peak_pitch_rad=max(r['pitch_up'] for r in rows),
                minimum_knee_m=min(r['knee_z'] for r in rows),recovered=recovered,
                nonfoot_substeps=sum(r['abnormal'] for r in rows),sim_time_s=final['t'],
                passed=bool(safe and (start=='return' or final['hold_s']>=.60)
                            and (start=='hold' or recovered))))
    write_json(out/'evaluation.json',reports)
    return reports


def evaluate(path, out, seeds, speed=.16, randomize=False, terrain='step', rise=None, reference_step=False):
    policy=session(path) if path else None
    contract=policy.get_modelmeta().custom_metadata_map.get('sar.contract') if policy else None
    if contract in (REAR_CONTRACT,GUIDED_REAR_CONTRACT):
        return evaluate_rear(path,out,seeds,randomize,guided=contract==GUIDED_REAR_CONTRACT)
    steps=contract==STEP_CONTRACT or reference_step
    low=(ActiveStepEnv(randomize=randomize,terrain=terrain) if steps else
         LowGaitEnv(randomize=randomize,profile='passage' if contract==PASSAGE_CONTRACT else 'flat'))
    out.mkdir(parents=True,exist_ok=True)
    reports=[]
    for seed in seeds:
        opts={'speed':speed}
        if rise is not None:opts['rise']=rise
        obs,_=low.reset(seed=seed,options=opts)
        rows=[]
        for _ in range(low.horizon):
            action=policy.run(None,{'low_observation':obs[None]})[0][0] if policy else np.zeros(12,np.float32)
            obs,reward,done,limit,info=low.step(action)
            rows.append(dict(info,reward=reward))
            if done or limit:
                break
        with (out/f'seed-{seed}.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        details=dict(terrain=rows[-1]['terrain'],rise_m=low.rise,rear_foot_final_x_m=rows[-1]['rear_foot_x']) if steps else {}
        reports.append(dict(seed=seed,randomized_plant=randomize,command_m_s=speed,**summarize(rows),**details))
    write_json(out/'evaluation.json',reports)
    return reports


class Checkpoints(BaseCallback):
    def __init__(self, path, interval):
        super().__init__()
        self.path=path
        self.interval=interval
        self.latest=0

    def _on_training_start(self):
        self.latest=self.num_timesteps

    def _on_step(self):
        if self.num_timesteps-self.latest>=self.interval:
            self.latest=self.num_timesteps
            self.model.save(self.path/f'ppo-{self.latest}')
        return True


class InferenceActor(torch.nn.Module):
    def __init__(self, policy):
        super().__init__()
        self.actor=policy.mlp_extractor.policy_net
        self.mean=policy.action_net

    def forward(self, observation):
        return torch.clamp(self.mean(self.actor(observation)),-1.,1.)


def export(checkpoint, path, profile='flat'):
    policy=PPO.load(checkpoint,device='cpu')
    actor=InferenceActor(policy.policy).eval()
    sample=torch.zeros((1,OBS_SIZE),dtype=torch.float32)
    torch.onnx.export(actor,(sample,),str(path),opset_version=17,dynamo=False,
                      input_names=['low_observation'],output_names=['low_residual'])
    model=onnx.load(path)
    is_rear=profile in ('rear','rear-guided')
    contract={'step':STEP_CONTRACT,'passage':PASSAGE_CONTRACT,'flat':CONTRACT,
              'rear':REAR_CONTRACT,'rear-guided':GUIDED_REAR_CONTRACT}[profile]
    skill='rear_balance' if is_rear else 'active_step' if profile=='step' else 'low_gait'
    onnx.helper.set_model_props(model,{'sar.contract':contract,'sar.policy_hz':'50','sar.skill':skill,
                                      'sar.joint_order':','.join(JOINTS)})
    onnx.checker.check_model(model)
    onnx.save(model,path)
    trial=(RearBalanceEnv(randomize=False,curriculum='full',guided=profile=='rear-guided') if is_rear else
           ActiveStepEnv(randomize=False,terrain='step') if profile=='step' else LowGaitEnv(randomize=False,profile=profile))
    obs,_=trial.reset(seed=77)
    test=np.concatenate((obs[None],np.zeros((1,OBS_SIZE),np.float32)))
    runtime=session(path)
    max_error=0.
    for row in test:
        with torch.no_grad():
            expected=actor(torch.from_numpy(row[None])).numpy()
        actual=runtime.run(None,{'low_observation':row[None]})[0]
        max_error=max(max_error,float(np.max(np.abs(expected-actual))))
        np.testing.assert_allclose(expected,actual,rtol=1e-4,atol=1e-6)
    write_json(path.with_suffix('.json'),{'contract':contract,'frequency_hz':50,'observations':OBS_SIZE,
               'outputs':12,'onnx_sha256':digest(path),'checkpoint_sha256':digest(checkpoint),
               'source_proto_sha256':digest(PROTO),'max_export_error':max_error})


def train(cfg, out, resume=None):
    started=time.monotonic()
    out.mkdir(parents=True,exist_ok=False)
    torch.set_num_threads(1)
    profile=cfg.get('profile','flat')
    plant=training_plant('step',.025,np.random.default_rng(0),False) if profile=='step' else plant_xml()
    (out/'sduog.xml').write_text(plant)
    write_json(out/'config.json',dict(cfg,proto_sha256=digest(PROTO),mujoco=mujoco.__version__,
                                    torch=torch.__version__,resume_sha256=digest(resume) if resume else None))
    is_rear=profile in ('rear','rear-guided')
    settings={k:cfg[k] for k in ('horizon','randomize')}
    if is_rear:
        settings.update(curriculum=cfg.get('curriculum','mixed'),guided=profile=='rear-guided')
        task=RearBalanceEnv
    else:
        settings.update(speed_min=cfg['speed_min'],speed_max=cfg['speed_max'])
        if profile=='step':
            settings['terrain']=cfg.get('terrain','mixed')
            task=ActiveStepEnv
        else:
            settings['profile']=profile
            task=LowGaitEnv
    env_cls=DummyVecEnv if cfg['envs']==1 else SubprocVecEnv
    extra={} if cfg['envs']==1 else {'start_method':'fork'}
    factories=[lambda: Monitor(task(**settings)) for _ in range(cfg['envs'])]
    vector=env_cls(factories,**extra)
    vector.seed(cfg['seed'])
    try:
        if resume:
            model=PPO.load(resume,env=vector,device='cpu')
        else:
            model=PPO('MlpPolicy',vector,device='cpu',seed=cfg['seed'],verbose=1,
                      n_steps=cfg['rollout_steps'],batch_size=cfg['batch_size'],
                      learning_rate=cfg['learning_rate'],n_epochs=cfg['epochs'],
                      policy_kwargs={'net_arch':{'pi':[64,64],'vf':[64,64]},
                                     'log_std_init':cfg.get('log_std_init',-1.85)})
            with torch.no_grad():
                model.policy.action_net.weight.mul_(.08)
                model.policy.action_net.bias.zero_()
        model.set_logger(configure(str(out),['csv','stdout']))
        model.learn(cfg['timesteps'],callback=Checkpoints(out,max(8192, cfg['timesteps']//4)),reset_num_timesteps=not resume)
        checkpoint=out/'ppo-final.zip'
        model.save(checkpoint)
    finally:
        vector.close()
    artifact=out/('rear-balance.onnx' if is_rear else 'active-step.onnx' if profile=='step' else 'low-gait.onnx')
    export(checkpoint,artifact,profile)
    write_json(out/'run.json',{'training_transitions':model.num_timesteps,'wall_seconds':time.monotonic()-started})
    evaluate(artifact,out/'evaluation',[101])
    evaluate(artifact,out/'randomized',[101,102,103],randomize=True,terrain=cfg.get('terrain','step'))
    if is_rear:
        evaluate_rear(None,out/'reference',[101],False,guided=profile=='rear-guided')
    else:
        evaluate(None,out/'reference',[101],reference_step=profile=='step')


def check(out):
    out.mkdir(parents=True,exist_ok=False)
    p=Chassis()
    np.testing.assert_allclose(p.model.opt.timestep,.002)
    assert p.model.nu==12 and list(p.model.actuator_trnid[:,0])==list(p.joints)
    np.testing.assert_allclose(p.model.actuator_ctrlrange[:,1], [24,24,36]*4)
    np.testing.assert_allclose(p.model.jnt_axis[p.joints], [[1,0,0],[0,-1,0],[0,-1,0]]*4)
    p.reset(NEUTRAL,.39)
    zero=p.data.site_xpos[p.foot_sites].copy()
    # Axis/sign and geometry parity with the runtime leg kinematics.
    for q in (NEUTRAL, NEUTRAL+np.tile([.16,-.13,.21],4)):
        p.reset(q,.39)
        for i,(hip,thigh,knee) in enumerate(q.reshape(4,3)):
            side=1 if i%2==0 else -1
            calf=.2 if i==0 else .197
            down=-.211*math.cos(thigh)-calf*math.cos(thigh+knee)
            expected=[(.1955 if i<2 else -.1955)+.211*math.sin(thigh)+calf*math.sin(thigh+knee),
                      side*(.0508+.0745*math.cos(hip))-down*math.sin(hip),
                      .39+side*.0745*math.sin(hip)+down*math.cos(hip)]
            np.testing.assert_allclose(p.data.site_xpos[p.foot_sites[i]],expected,atol=5e-6)
    p.reset(NEUTRAL,.35)
    for _ in range(75):
        p.advance(NEUTRAL,80.,1.7,24.)
    forces,abnormal=p.contacts()
    assert np.all(forces>5) and abnormal==0 and p.height>.27
    stand=dict(height_m=float(p.height),vertical_forces_n=forces.tolist(),mass_kg=float(p.model.body_mass.sum()),
               neutral_foot_positions_m=zero.tolist())
    trained=session(COURSE)
    names=[i.name for i in trained.get_inputs()]
    previous=np.zeros(12)
    history=None
    start=p.data.qpos.copy()
    rows=[]
    for i in range(400):
        command=[.18 if 50<=i<300 else 0.,0.,0.]
        vel,angular=p.twist()
        obs=np.concatenate((angular,-p.rotation[2],command,p.q-NEUTRAL,p.dq,previous)).astype(np.float32)
        history=np.tile(obs,20) if history is None else np.concatenate((history[45:],obs))
        previous=trained.run(None,{names[0]:obs[None],names[1]:history[None]})[0][0]
        hit=p.advance(NEUTRAL+.25*previous,25.,.5,24.)
        vel,angular=p.twist()
        rows.append([round(i*DT,3),float(p.data.qpos[0]-start[0]),float(p.data.qpos[1]-start[1]),
                     float(p.height),float(vel[0]),hit])
    with (out/'course.csv').open('w',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['time','dx','dy','height','vx','abnormal_contacts'])
        writer.writerows(rows)
    report=dict(standing=stand,course=dict(distance_x_m=rows[299][1]-rows[50][1],
                drift_y_m=rows[299][2]-rows[50][2], min_height_m=min(r[3] for r in rows),
                mean_drive_velocity_m_s=float(np.mean([r[4] for r in rows[50:300]])),
                abnormal_contact_substeps=sum(r[5] for r in rows)))
    report['reference']=evaluate(None,out/'reference',[101])
    write_json(out/'check.json',report)
    print(json.dumps(report,indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_subparsers(dest='mode',required=True)
    for name in ('check','train','evaluate','export'):
        sub=modes.add_parser(name)
        sub.add_argument('--output',type=Path,required=True)
        if name=='train':
            sub.add_argument('--config',type=Path,default=Path(__file__).with_name('config.json'))
            sub.add_argument('--steps',type=int)
            sub.add_argument('--resume',type=Path)
        if name=='export':
            sub.add_argument('--checkpoint',type=Path,required=True)
            sub.add_argument('--profile',choices=('flat','passage','step','rear','rear-guided'),default='flat')
        if name=='evaluate':
            sub.add_argument('--policy',type=Path)
            sub.add_argument('--speed',type=float,default=.16)
            sub.add_argument('--seed',type=int,nargs='+',default=[101,102])
            sub.add_argument('--randomize',action='store_true')
            sub.add_argument('--terrain',choices=('step','stairs','rubble','mixed'),default='step')
            sub.add_argument('--rise',type=float)
    args=parser.parse_args()
    if args.mode=='check':
        check(args.output)
    elif args.mode=='train':
        cfg=json.loads(args.config.read_text())
        if args.steps is not None:
            cfg['timesteps']=args.steps
        if min(cfg['timesteps'],cfg['rollout_steps'],cfg['envs'])<1:
            parser.error('Training steps, rollout length and environment count must be positive')
        train(cfg,args.output,args.resume)
    elif args.mode=='evaluate':
        print(json.dumps(evaluate(args.policy,args.output,args.seed,args.speed,args.randomize,args.terrain,args.rise),indent=2))
    else:
        export(args.checkpoint,args.output,args.profile)


if __name__=='__main__':
    main()
