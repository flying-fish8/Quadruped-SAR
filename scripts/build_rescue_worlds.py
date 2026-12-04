#!/usr/bin/env python3
"""Add search cameras and an independent evaluator; preserve navigation worlds."""
import re
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common.wbt import nodes


def build():
    original = (ROOT/'worlds/SAR_small_showcase.wbt').read_text()
    for variant in ('rescue', 'rescue_shifted', 'rescue_empty'):
        text = original.replace('Navigation Showcase', 'Autonomous Search / '+variant)
        # Search variants use opaque partitions so victims cannot all be seen
        # above the original 0.62 m navigation walls from the starting hall.
        text = text.replace(' 0.62\n', ' 1.8\n')
        text = text.replace('translation 1.0 3.7 0.39','translation 1.2 4.0 0.39')
        text = text.replace('controller "m1_supervisor"', 'controller "rescue_supervisor"')
        text = text.replace('    Display { name "navigation display"', '''    Camera {
      translation 0.24 0 0.20
      name "search camera"
      width 320
      height 240
      fieldOfView 1.3
      near 0.05
    }
    Display { name "navigation display"''')
        changes=[];index=0
        for kind,a,b,block in nodes(text):
            if kind=='Wall':
                replacements={
                    'wall(3)': [('translation -1.65 2.524 0','translation -1.775 2.524 0'),('size 0.05 2.05 1.8','size 0.05 1.8 1.8')],
                    'wall(4)': [('translation -0.65 3.05 0','translation -0.9 3.05 0')],
                    'wall(5)': [('translation 0.4 3.05 0','translation 0.65 3.05 0')],
                    'wall(6)': [('translation 1.876 2.524 0','translation 2.001 2.524 0'),('size 0.05 3 1.8','size 0.05 2.75 1.8')],
                }
                name=re.search(r'name "([^"]+)"',block)
                if name and name[1] in replacements:
                    for old,new in replacements[name[1]]:block=block.replace(old,new)
                    changes.append((a,b,block))
            if kind=='Victim':
                index+=1
                if variant=='rescue_empty':changes.append((a,b,''))
                elif variant=='rescue_shifted':
                    x,y=[(-1.4,-.8),(.5,.8),(5.4,2.0)][index-1]
                    changes.append((a,b,re.sub(r'translation [^\n]+',f'translation {x} {y} 0.850',block)))
        for a,b,block in reversed(changes):text=text[:a]+block+text[b:]
        if variant=='rescue_shifted':
            text=text.replace('translation 2.6 3.15 0.325','translation 2.85 3.10 0.325').replace('translation 4.05 4.25 0.325','translation 4.3 4.3 0.325')
        if variant=='rescue_empty':
            text+='''
# Squat red distractor: same hue as a victim, deliberately different silhouette.
SolidBox {
 translation 5.2 1.4 0.15
 name "red box distractor"
 size 0.4 0.4 0.3
 appearance PBRAppearance { baseColor 1 0 0 roughness 1 metalness 0 }
}
'''
        (ROOT/f'worlds/SAR_small_{variant}.wbt').write_text(text)
        print(variant)


if __name__=='__main__':build()
