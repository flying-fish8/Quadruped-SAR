#!/usr/bin/env python3
"""Create a reduced Small presentation scene without rewriting existing test worlds."""
from pathlib import Path
import re,sys,json
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from common.wbt import nodes

def build():
 source=ROOT/'worlds/SAR_small_m1.wbt';text=source.read_text();changes=[];removed=[];retained=[]
 keep={'WorldInfo','Viewpoint','Background','DirectionalLight','Floor','Wall','Window','Door','Victim','Sduog','Robot','StraightStairs'}
 for kind,a,b,block in nodes(text):
  name=re.search(r'\bname\s+"([^"]+)"',block);label=name[1] if name else kind
  retain=(kind in keep or 'DEF BAFFLE_' in block or 'M1 gentle descent' in block or
          (kind=='Table' and 'table(2)' in block) or
          (kind=='SolidBox' and any('"debris('+str(i)+')"' in block for i in [8,12,16])))
  replacement=block
  if not retain:replacement='';removed.append(dict(type=kind,name=label))
  else:
   retained.append(dict(type=kind,name=label))
   if kind=='WorldInfo':replacement=block.replace('Quadruped-SAR M1 — online lidar navigation','Quadruped-SAR / Navigation Showcase')
   if kind=='Floor':
    start=block.index('  appearance ');replacement=block[:start]+'''  appearance PBRAppearance { baseColor 0.76 0.80 0.83 roughness 1 metalness 0 }
}'''
   if kind=='Sduog':replacement=block.replace('  sensors [','''  window "navigation"
  sensors [
    Display { name "navigation display" width 720 height 470 }
''',1)
  if replacement!=block:changes.append((a,b,replacement))
 for a,b,replace in reversed(changes):text=text[:a]+replace+text[b:]
 # Keep unused EXTERNPROTO declarations: some surviving nodes use prior DEF materials.
 dest=ROOT/'worlds/SAR_small_showcase.wbt';dest.write_text(text)
 (ROOT/'docs/showcase-layout.json').write_text(json.dumps(dict(source=source.name,removed=removed,retained=retained),ensure_ascii=False,indent=2)+'\n')
 print('Showcase: removed',len(removed),'retained',len(retained),'top-level objects')
if __name__=='__main__':build()
