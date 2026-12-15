"""Independent finite-sample geometry screen for the S-5 convex collision meshes."""
from itertools import combinations
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import model as m


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from elbot_moveit.geometry import local, mesh, separating_axis


def main():
    description = Path(os.environ['ELBOT_DESCRIPTION'])
    cfg = m.build(description / 'urdf/elbot_s5.urdf')
    robot = ET.fromstring(cfg['robot_description'])
    semantic = ET.fromstring(cfg['robot_description_semantic'])
    states = m.poses(semantic)
    joints = [robot.find(f"joint[@name='{name}']") for name in m.JOINTS+['tool0_fixed']]
    shapes = [mesh(robot.find(f"link[@name='{name}']"), description) for name in m.LINKS[:-1]]
    pairs = [(i,j) for i,j in combinations(range(len(shapes)), 2) if j > i+1]
    assert len(pairs) == 15
    cache = {pair: [] for pair in pairs}
    target = np.array(states['demo'])
    assert states['cad_zero'] == [0]*6
    duration = 3.
    # Analytical peaks for s(u) = 10u^3 - 15u^4 + 6u^5 on [0,1].
    vmax = abs(target).max()*1.875/duration
    amax = abs(target).max()*10/np.sqrt(3)/duration**2
    assert vmax < m.VELOCITY and amax < m.ACCELERATION
    print(f'Synthetic sweep, peak {vmax:.6f} rad/s, {amax:.6f} rad/s^2')
    assert separating_axis(shapes[0], shapes[0], []) is None
    bad = {}
    reference = []
    for n, u in enumerate(np.linspace(0., 1., 121)):
        q = target * (u**3 * (10 - 15*u + 6*u*u))
        frames = [np.eye(4)]
        for j, angle in zip(joints, [*q, 0.]):
            frames.append(frames[-1] @ local(j, angle))
        reference.append(dict(position=q.tolist(), tool=frames[-1].tolist()))
        if n in (0, 60, 120):
            print(n, 'tool0 XYZ (m)', frames[-1][:3,3].round(7).tolist())
        world = [(np.einsum('ik,jk->ij', p, f[:3,:3]) + f[:3,3], np.einsum('ik,jk->ij', normals, f[:3,:3]))
                 for (p,normals),f in zip(shapes,frames)]
        for pair in pairs:
            i,j = pair
            axis = separating_axis(world[i],world[j], cache[pair])
            if axis is None:
                bad.setdefault(pair, []).append(n)
            else:
                cache[pair] = axis
    for (i,j), samples in bad.items():
        print('Unresolved pair', m.LINKS[i], m.LINKS[j], len(samples), samples[:5])
    if bad:
        raise SystemExit('Failed to separate all pairs')
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(json.dumps(reference, allow_nan=False))
    print('121 samples x 15 nonadjacent pairs = 1815 separating projections confirmed')


if __name__ == '__main__':
    main()
