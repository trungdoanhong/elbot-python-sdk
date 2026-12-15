"""Check that the synthetic obstacle blocks interpolation but admits a sampled bypass."""
from itertools import combinations
import json
import sys
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from geometry import local, mesh, separating_axis, m
from scenario import GOAL, MID, CENTER, RADIUS, interpolate


def main():
    folder = Path(os.environ['ELBOT_DESCRIPTION'])
    cfg = m.build(folder / 'urdf/elbot_s5.urdf')
    robot = ET.fromstring(cfg['robot_description'])
    joints = [robot.find(f"joint[@name='{name}']") for name in m.JOINTS]
    shapes = [mesh(robot.find(f"link[@name='{name}']"), folder) for name in m.LINKS[:-1]]
    center = np.array(CENTER)
    pairs = [pair for pair in combinations(range(7), 2) if pair[1] > pair[0]+1]
    axes = {pair: [] for pair in pairs}

    def world(q):
        mat = np.eye(4)
        out = []
        for i, (pts, normals) in enumerate(shapes):
            if i:
                j = joints[i-1]
                lo, hi = [float(j.find('limit').get(x)) for x in ('lower', 'upper')]
                assert lo <= q[i-1] <= hi
                mat = np.einsum('ij,jk->ik', mat, local(j, q[i-1]))
            out.append((np.einsum('ik,jk->ij', pts, mat[:3,:3])+mat[:3,3],
                        np.einsum('ik,jk->ij', normals, mat[:3,:3])))
        for i, j in pairs:
            sep = separating_axis(out[i], out[j], axes[i,j])
            if sep is None:
                raise ValueError(f'Unresolved self collision {i}, {j} at {q}')
            axes[i,j] = sep
        return out

    def bound(shape):
        # A positive lower bound proves sphere separation from the link's AABB.
        points = shape[0]
        delta = np.maximum(0., np.maximum(points.min(0)-center, center-points.max(0)))
        return np.linalg.norm(delta)-RADIUS

    points = world(MID)[6][0]
    d = np.linalg.norm(points-center, axis=1)
    assert np.all(d < RADIUS)
    print(f'Direct midpoint: entire link_6 hull inside test sphere, max vertex radius {max(d):.6f} m')
    start = [0.]*6
    print('Endpoint lower bounds (m):', [round(float(min(map(bound, world(q)))), 5)
                                          for q in (start, GOAL)])
    # Small independent search in a family of lifted paths. This is not OMPL.
    for lift in (0., .04, .08, .12, .16, .20, .24, .28, .32):
        via = [start, [0., lift, 0., 0., 0., 0.], [GOAL[0], lift, 0., 0., 0., 0.], GOAL]
        samples = []
        for a, b in zip(via, via[1:]):
            for step in range(80):
                u = step/80.
                samples.append(interpolate(a, b, u**3*(10 - 15*u + 6*u*u)))
        samples.append(GOAL)
        gap = min(min(map(bound, world(q))) for q in samples)
        if gap >= .01:
            break
        print(f'J2={lift:.2f} rad: rejected by conservative clearance check')
    else:
        raise ValueError('No sampled bypass with required clearance')
    print(f'Independent bypass J2={lift:.2f} rad: {len(samples)} samples, '
          f'{len(samples)*len(pairs)} self pairs, min sphere separation bound {gap:.6f} m')
    if len(sys.argv) == 2:
        Path(sys.argv[1]).write_text(json.dumps(samples, allow_nan=False))


if __name__ == '__main__':
    main()
