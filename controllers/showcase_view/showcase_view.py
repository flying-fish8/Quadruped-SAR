"""Show collision-free stage dressing only in the spectator view."""
import sys

from controller import Supervisor


supervisor = Supervisor()
decor = supervisor.getFromDef('SHOWCASE_DECOR')
sensors = [supervisor.getFromDef(name) for name in sys.argv[1:]]
if decor is None or not sensors or any(sensor is None for sensor in sensors):
    raise RuntimeError('Research station render layer or sensor DEF missing')

for sensor in sensors:
    decor.setVisibility(sensor, False)
print(f'[Showcase] Spectator decoration excluded from {len(sensors)} camera/lidar views.', flush=True)

while supervisor.step(200) != -1:
    pass
