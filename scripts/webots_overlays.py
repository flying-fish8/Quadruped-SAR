"""Keep inactive Webots texture overlays hidden without changing the world."""
from pathlib import Path
import re


CAMERA_LAYOUTS = ('primary', 'all', 'off')


def configure(world, robots, *, navigation=False, camera=False, camera_mode=None, skills=False, reset=False,
              open_navigation=False):
    world=Path(world)
    project=world.with_name('.'+world.stem+'.wbproj')
    lines=project.read_text().splitlines() if project.exists() else ['Webots Project File version R2025a']
    device='renderingDevicePerspectives: '
    desired={}
    layouts={}
    camera_visibility={}
    primary=None
    for index,robot in enumerate(robots):
        if robot.startswith('sduog') or robot=='SDUog':
            desired[f'{robot}:display']=(False,False)
        desired[f'{robot}:navigation display']=(index==0,navigation)
        if index==0:
            primary=f'{robot}:navigation display'
            layouts[primary]='0.70;0.01;0.02'
        camera_key=f'{robot}:search camera'
        show_camera=camera and (camera_mode=='all' or (camera_mode=='primary' and index==0))
        desired[camera_key]=(show_camera,camera)
        if camera_mode is not None:
            camera_visibility[camera_key]=show_camera
        layouts[camera_key]=f'0.65;0.99;{0.02+0.30*index:.2f}'
        desired[f'{robot}:skill display']=(index==0,skills)
    remaining=desired.copy()
    for index,line in enumerate(lines):
        match=re.fullmatch(r'renderingDevicePerspectives: ([^;]+);([01]);(.+)',line)
        if match and match[1] in remaining:
            key=match[1]
            default,enabled=remaining.pop(key)
            visible=default if reset else match[2]=='1' or (open_navigation and key==primary)
            visible=enabled and camera_visibility.get(key,visible)
            tail=layouts.get(key,'1;0;0') if reset else match[3]
            lines[index]=f'{device}{key};{int(visible)};{tail}'
    for key,(default,enabled) in remaining.items():
        tail=layouts.get(key,'1;0;0')
        lines.append(f'{device}{key};{int(enabled and default)};{tail}')
    content='\n'.join(lines)+'\n'
    if not project.exists() or project.read_text()!=content:
        project.write_text(content)
    return project
