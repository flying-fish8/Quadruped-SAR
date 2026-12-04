#!/usr/bin/env python3
"""Export an observed-map/physical-trajectory figure. Optional Pillow dependency."""
import argparse,csv,json
from pathlib import Path
from PIL import Image,ImageDraw

def render(folder):
 folder=Path(folder);im=Image.new('RGB',(1000,480),'#f8fafc');d=ImageDraw.Draw(im)
 def project(x,y):return (50+(x-.3)*140,400-(y-2.4)*140)
 for r in csv.DictReader((folder/'occupancy.csv').open()):
  x,y=float(r['x']),float(r['y'])
  if not (.3<x<6.7 and 2.4<y<5):continue
  a,b=project(x,y);col='#334155' if int(r['log_odds'])>=2 else '#dce7ed'
  d.rectangle((a-5,b-5,a+5,b+5),fill=col)
 rows=list(csv.DictReader((folder/'pose.csv').open()))
 points=[project(float(r['x']),float(r['y'])) for r in rows]
 d.line(points,fill='#d44228',width=4)
 for p,label,col in [(points[0],'START','#059669'),(points[-1],'STOP','#2563eb')]:
  a,b=p;d.ellipse((a-6,b-6,a+6,b+6),fill=col);d.text((a-8,b+10),label,fill=col)
 a,b=project(6.05,3.35);d.ellipse((a-12,b-12,a+12,b+12),outline='#2563eb',width=2)
 for x in range(1,7):
  a,b=project(x,2.4);d.text((a,b+15),f'{x} m',fill='#334155')
 d.text((30,16),'M1: measured lidar occupancy + Supervisor physical trajectory',fill='#0f172a')
 d.text((30,445),'Dark: sensed occupied | pale: observed free | red: physical path | ring: goal',fill='#334155')
 im.save(folder/'trajectory.png')
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('results',type=Path);a=p.parse_args();render(a.results)
