#!/usr/bin/env python3
"""Small SAR navigation course; the original M0 maps remain available."""
from pathlib import Path
import sys,re
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from common.wbt import nodes

def build(terrain=True,shifted=False):
 s=(ROOT/'worlds/SAR_small_disaster.wbt').read_text();changes=[]
 for kind,a,b,block in nodes(s):
  pos=re.search(r'translation\s+([-\d.]+)\s+([-\d.]+)',block)
  if kind not in ('Wall','Door','Floor','Sduog','Robot','Viewpoint') and pos:
   x,y=map(float,pos.groups())
   if -.1<x<6.5 and 2.1<y<4.8:changes.append((a,b,'# Relocated furnishing/debris from the M1 commissioning corridor.'))
  if kind=='Robot' and 'm0_supervisor' in block:changes.append((a,b,block.replace('m0_supervisor','m1_supervisor')))
 for a,b,r in reversed(changes):s=s[:a]+r+s[b:]
 s=s.replace('title "Quadruped-SAR M0 — small"','title "Quadruped-SAR M1 — online lidar navigation"')
 s=s.replace('  translation 1.0 3.7 0.39','''  translation 1.0 3.7 0.39
  sensors [
    Lidar {
      translation 0 0 0.16
      name "navigation lidar"
      horizontalResolution 180
      fieldOfView 6.283185307
      numberOfLayers 3
      verticalFieldOfView 0.6
      minRange 0.1
      maxRange 6
      noise 0.0003
    }
  ]''')
 # Existing IEEE SolidBox, alternating passage openings force a curved path.
 for name,x,y,dx,dy in [('baffle_1',2.6,3.15 if not shifted else 3.05,.20,1.15),('baffle_2',4.05,4.25 if not shifted else 4.35,.20,1.05)]:
  s+=f'''\nDEF {name.upper()} SolidBox {{
 translation {x} {y} 0.325
 name "{name}"
 size {dx} {dy} 0.65
 appearance PBRAppearance {{ baseColor 0.75 0.35 0.12 roughness 1 metalness 0 }}
}}\n'''
 if terrain:
  s=s.replace('WorldInfo {','EXTERNPROTO "../vendor/webots/projects/objects/stairs/protos/StraightStairs.proto"\nWorldInfo {',1)
  s+='''
# Course Map4 uses 0.2 m treads and 0.06 m risers. Commission gradually:
# reuse the standard stairs at 0.30 m treads / 0.015 m risers, rails removed.
DEF LOW_STAIRS StraightStairs {
 translation 4.8 3.65 0.001
 name "M1 low steps"
 stepSize 0.30 1.7 0.012
 stepRise 0.015
 nSteps 2
 stringerWidth 0.005
 leftRail []
 rightRail []
}
# Descending 2.9-degree ramp, top joins the 3 cm second tread at x=5.25.
Solid {
 translation 5.55 3.65 0.010
 rotation 0 1 0 0.0499584
 name "M1 gentle descent"
 children [ Shape {
  appearance PBRAppearance { baseColor 0.45 0.5 0.4 roughness 1 metalness 0 }
  geometry DEF RAMP_GEOMETRY Box { size 0.601 1.7 0.010 }
 } ]
 boundingObject USE RAMP_GEOMETRY
}
'''
 name='SAR_small_m1'+('_shifted' if shifted else '_flat' if not terrain else '')+'.wbt'
 (ROOT/'worlds'/name).write_text(s)

if __name__=='__main__':
 build(False);build();build(True,True)
 print('Generated M1 flat, terrain and shifted obstacle courses.')
