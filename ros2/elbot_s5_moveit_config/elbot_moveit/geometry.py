"""S-5 CAD transforms and convex mesh separation, in metres and radians."""
import struct

import numpy as np


def vec(el, key):
    return np.array([float(v) for v in el.get(key).split()])


def local(joint, angle):
    origin = joint.find('origin')
    if np.any(vec(origin, 'rpy')):
        raise ValueError('This independent check expects zero S-5 joint origin rotations')
    out = np.eye(4)
    out[:3, 3] = vec(origin, 'xyz')
    if joint.get('type') == 'revolute':
        axis = vec(joint.find('axis'), 'xyz')
        x, y, z = axis / np.linalg.norm(axis)
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        out[:3, :3] += np.sin(angle)*k + (1 - np.cos(angle))*(k @ k)
    return out


def mesh(link, description):
    collision, = link.findall('collision')
    if collision.find('origin') is not None:
        raise ValueError('Unexpected mesh offset')
    entry = collision.find('geometry/mesh')
    if entry.get('scale', '1 1 1') != '1 1 1':
        raise ValueError('Expected collision mesh in metres')
    name = entry.get('filename').removeprefix('package://elbot_s5_description/')
    file = (description / name).resolve()
    if description.resolve() not in file.parents or file.suffix.lower() != '.stl':
        raise ValueError('Invalid model path')
    raw = file.read_bytes()
    n, = struct.unpack_from('<I', raw, 80)
    if not n or len(raw) != 84 + 50*n:
        raise ValueError('Malformed binary STL')
    faces = np.frombuffer(raw, dtype=[('normal', '<3f4'), ('v', '<9f4'), ('tag', '<u2')],
                          offset=84)['v'].astype(float).reshape(-1, 3, 3)
    if not np.isfinite(faces).all():
        raise ValueError('Nonfinite mesh')
    points = np.unique(faces.reshape(-1, 3), axis=0)
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b-a, c-a)
    normals = normals[np.linalg.norm(normals, axis=1) > 1e-14]
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return points, normals


def separating_axis(a, b, previous):
    # A separating projection proves disjointness. No axis found is inconclusive.
    p, pn = a
    q, qn = b
    for group in (previous, np.eye(3), pn, qn):
        for start in range(0, len(group), 64):
            axes = group[start:start+64]
            pp, qq = np.einsum('ik,jk->ij', p, axes), np.einsum('ik,jk->ij', q, axes)
            if not np.isfinite(pp).all() or not np.isfinite(qq).all():
                raise ValueError('Nonfinite projection')
            gaps = np.maximum(pp.min(0) - qq.max(0), qq.min(0) - pp.max(0))
            if gaps.max() > 1.e-7:
                return axes[[gaps.argmax()]]
    return None
