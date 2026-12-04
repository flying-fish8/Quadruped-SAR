"""Build the training plant from Webots collision primitives and rigid-body data."""
import argparse
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PROTO = ROOT/'protos/Sduog.proto'
LEGS = ('FL', 'FR', 'RL', 'RR')
JOINTS = [f'{leg}_{joint}_joint' for leg in LEGS for joint in ('hip', 'thigh', 'calf')]
TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|#[^\n]*|[\[\]{}]|[^\s\[\]{},]+')
POSITION = '0 0 0'
ANGLE = '1 0 0 0'


def tokens(source):
    return [v for v in TOKEN.findall(source) if not v.startswith('#')]


def end(values, start):
    depth = 0
    close = {'[': ']', '{': '}'}[values[start]]
    for i in range(start, len(values)):
        value = values[i]
        depth += (value == values[start]) - (value == close)
        if not depth:
            return i
    raise ValueError('Unbalanced PROTO')


def node(values, i):
    if values[i]=='DEF':
        i+=2
    start = i+1
    last = end(values, start)
    return (values[i], values[start+1:last]), last+1


def fields(contents):
    fields = {}
    i = 0
    while i<len(contents):
        key = contents[i]
        i += 1
        if contents[i]=='[':
            last = end(contents, i)
            fields[key] = contents[i+1:last]
            i = last+1
        elif i+1<len(contents) and (contents[i]=='DEF' or contents[i+1]=='{'):
            fields[key], i = node(contents, i)
        elif contents[i] in ('IS','USE'):
            fields[key] = contents[i:i+2]
            i += 2
        else:
            last = i+1
            while last<len(contents) and re.fullmatch(r'[+\-.eE\d]+',contents[last]):
                last+=1
            fields[key] = contents[i:last]
            i = last
    return fields


def children(values):
    i = 0
    while i<len(values):
        if values[i]=='IS':
            i+=2
            continue
        item,i = node(values,i)
        yield item


def scalar(f, key, default):
    return ' '.join(f.get(key, default.split()))


def inertial(body, physics):
    p = fields(physics[1])
    mass = float(scalar(p,'mass','0'))
    if mass<=0:
        raise ValueError('Expected explicit rigid body mass')
    com = scalar(p,'centerOfMass',POSITION)
    if 'inertiaMatrix' in p:
        inertial = {'fullinertia':scalar(p,'inertiaMatrix','')}
    else:
        # The 1 g Webots force-sensor sphere uses density-derived inertia.
        inertia = .4*mass*.028**2
        inertial = {'diaginertia': f'{inertia} {inertia} {inertia}'}
    ET.SubElement(body,'inertial',mass=str(mass),pos=com,**inertial)


def collision(parent, entry, prefix):
    if entry[0]=='USE':
        # All four force-3d devices refer to the coined 28 mm foot sphere.
        ET.SubElement(parent,'geom',name=prefix,type='sphere',size='.028')
        return
    kind, content = entry
    f = fields(content)
    if kind=='Pose':
        # A geom in the pose uses the same local shape transform. Current chassis
        # poses contain a single primitive and no compound rotation stack.
        shapes = list(children(f['children']))
        if len(shapes)!=1 or shapes[0][0] in ('Pose','Group'):
            raise ValueError('Unsupported compound collision pose')
        collision(parent,shapes[0],prefix)
        parent[-1].set('pos',scalar(f,'translation',POSITION))
        parent[-1].set('axisangle',scalar(f,'rotation',ANGLE))
    elif kind=='Group':
        seen = set()
        for child in children(f['children']):
            signature=(child[0],tuple(child[1]))
            if signature not in seen:
                collision(parent,child,f'{prefix}_{len(seen)}')
                seen.add(signature)
    else:
        if kind=='Box':
            size=' '.join(str(float(v)/2) for v in f['size'])
        elif kind=='Cylinder':
            size=f'{f["radius"][0]} {float(f["height"][0])/2}'
        elif kind=='Sphere':
            size=f['radius'][0]
        else:
            raise ValueError(f'Unsupported collision geometry {kind}')
        ET.SubElement(parent,'geom',name=prefix,type=kind.lower(),size=size)


def model_xml(proto=PROTO):
    source = tokens(Path(proto).read_text())
    robot,_ = node(source, source.index('Robot'))
    scene = ET.Element('mujoco',model='SDUog from Sduog.proto')
    ET.SubElement(scene,'compiler',angle='radian',autolimits='true',fusestatic='false')
    ET.SubElement(scene,'option',timestep='.002',gravity='0 0 -9.81',integrator='implicitfast')
    defaults=ET.SubElement(scene,'default')
    ET.SubElement(defaults,'geom',contype='2',conaffinity='1',friction='1 .005 .0001',
                  solref='.012 1',solimp='.9 .95 .001')
    world=ET.SubElement(scene,'worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='0 0 .1',contype='1',conaffinity='2',priority='1')
    act=ET.SubElement(scene,'actuator')
    motors = {}

    def link(parent,name,values,hinge=None):
        f=fields(values)
        pos=scalar(f,'translation',POSITION) if hinge else POSITION
        rot=scalar(f,'rotation',ANGLE)
        body=ET.SubElement(parent,'body',name=name,pos=pos)
        if hinge:
            h,m=hinge
            body.set('axisangle',rot)
            joint=m['name'][0].strip('"')
            ET.SubElement(body,'joint',name=joint,type='hinge',pos=POSITION,
                          axis=scalar(h,'axis','1 0 0'),ref=scalar(h,'position','0'),
                          range=f'{m["minPosition"][0]} {m["maxPosition"][0]}')
            motors[joint]=float(m['maxTorque'][0])
        elif name=='trunk':
            body.set('pos','0 0 .39')
            ET.SubElement(body,'freejoint',name='base')
        else:
            body.set('pos',scalar(f,'translation',POSITION))
            body.set('axisangle',rot)
        inertial(body,f['physics'])
        if 'boundingObject' in f:
            collision(body,f['boundingObject'],name+'_collision')
        if name.endswith('_foot'):
            ET.SubElement(body,'site',name=name+'_site',pos=POSITION,size='.01')
        for kind, child in children(f.get('children',[])):
            if kind=='HingeJoint':
                joint=fields(child)
                h=fields(joint['jointParameters'][1])
                m=next(fields(v) for k,v in children(joint['device']) if k=='RotationalMotor')
                endpoint=joint['endPoint'][1]
                p=fields(endpoint)
                if not all(math.isclose(float(a),float(b),abs_tol=1e-6)
                           for a,b in zip(p['translation'],h['anchor'])):
                    raise ValueError('Position requires a joint anchor offset')
                link(body,p['name'][0].strip('"'),endpoint,(h,m))
            elif kind in ('Solid','TouchSensor'):
                fixed=fields(child)
                if 'physics' in fixed:
                    link(body,fixed['name'][0].strip('"').replace(' ','_'),child)
    link(world,'trunk',robot[1])
    for name in JOINTS:
        cap=motors[name]
        ET.SubElement(act,'motor',name=name+'_motor',joint=name,ctrlrange=f'{-cap} {cap}')
    ET.indent(scene)
    return ET.tostring(scene,encoding='unicode')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    args.output.write_text(model_xml()+'\n')
