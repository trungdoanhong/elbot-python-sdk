"""Numerical CAD kinematics. Angles in radians, lengths in metres."""
from itertools import combinations, product
import math
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import local, mesh, separating_axis

JOINTS = tuple('joint_' + str(i) for i in range(1, 7))
LINKS = ('base_link',) + tuple('link_' + str(i) for i in range(1, 7))
BOX_AXES = np.eye(3)
CORNERS = np.array(list(product([-.5, .5], repeat=3)))


class PlanningError(RuntimeError):
    pass


def vector(values, size):
    if any(isinstance(v, (bool, np.bool_)) for v in np.asarray(values, dtype=object).flat):
        raise ValueError('Booleans are not coordinates')
    a = np.asarray(values)
    if a.shape != (size,) or a.dtype.kind not in 'iuf' or not np.isfinite(a).all():
        raise ValueError(f'Expected {size} finite numbers')
    return a.astype(float)


def mm(a, b):
    return np.einsum('ij,jk->ik', a, b)


def rotation_error(r):
    # A log map, including the 180-degree case.
    angle = math.acos(float(np.clip((np.trace(r)-1)/2, -1, 1)))
    skew = np.array([r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1]])
    if angle < 1.e-7:
        return .5*skew
    if math.pi-angle < 1.e-5:
        axis = np.linalg.eigh(r+r.T)[1][:, -1]
        return angle*axis*(-1 if axis.dot(skew) < 0 else 1)
    return skew*(.5*angle/math.sin(angle))


def rotation(xyzw):
    v = vector(xyzw, 4)
    if not math.isclose(float(np.linalg.norm(v)), 1., abs_tol=1.e-5):
        raise ValueError('Use a unit quaternion in XYZW order')
    x,y,z,w = v/np.linalg.norm(v)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def quaternion(r):
    a = rotation_error(r)
    angle = np.linalg.norm(a)
    k = math.sin(angle/2)/angle if angle else .5
    return tuple(map(float, [*(a*k), math.cos(angle/2)]))


def box(center, size):
    transform = np.eye(4)
    transform[:3,3] = vector(center, 3)
    dimensions = vector(size, 3)
    if np.any(dimensions <= 0):
        raise ValueError('All box dimensions must be positive')
    return transform, dimensions


def transform(shape, frame):
    p, normals = shape
    return (np.einsum('ik,jk->ij', p, frame[:3,:3])+frame[:3,3],
            np.einsum('ik,jk->ij', normals, frame[:3,:3]))


class Model:
    def __init__(self, directory):
        root = ET.parse(directory/'urdf/elbot_s5.urdf').getroot()
        if root.get('name') != 'elbot_s5':
            raise ValueError('Use elbot_s5_description')
        self.joints = [root.find(f"joint[@name='{n}']") for n in (*JOINTS,'tool0_fixed')]
        if len(root.findall('joint')) != 7 or any(j is None for j in self.joints):
            raise ValueError('Unexpected S-5 joint count')
        for i,j in enumerate(self.joints):
            child = LINKS[i+1] if i < 6 else 'tool0'
            if (j.get('type') != ('revolute' if i < 6 else 'fixed')
                    or j.find('parent').get('link') != LINKS[i]
                    or j.find('child').get('link') != child):
                raise ValueError('Unexpected S-5 joint topology')
        self.limits = np.array([[float(j.find('limit').get(k)) for j in self.joints[:6]]
                                for k in ('lower','upper')])
        if not np.isfinite(self.limits).all() or np.any(self.limits[0] >= self.limits[1]):
            raise ValueError('Invalid CAD joint limits')
        self.shapes = [mesh(root.find(f"link[@name='{link}']"),directory) for link in LINKS]
        self.axes = {(i,j): [] for i,j in combinations(range(7),2) if j>i+1}

    def frames(self, q):
        frames = [np.eye(4)]
        for j, angle in zip(self.joints, (*q,0.)):
            frames.append(mm(frames[-1],local(j,angle)))
        return frames

    def ik(self, seed, xyz, orientation):
        q = np.array(seed, dtype=float)
        for _ in range(120):
            frames = self.frames(q)
            t = frames[-1]
            pos = xyz-t[:3,3]
            rot = rotation_error(mm(orientation,t[:3,:3].T))
            if np.linalg.norm(pos) < 2.e-5 and np.linalg.norm(rot) < 1.e-4:
                return q
            cols = []
            for j, f in zip(self.joints[:6],frames[1:]):
                axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
                axis = f[:3,:3].dot(axis/np.linalg.norm(axis))
                cols.append(np.r_[np.cross(axis,t[:3,3]-f[:3,3]), .25*axis])
            jac = np.array(cols).T
            step = jac.T.dot(np.linalg.solve(mm(jac,jac.T)+np.eye(6)*1.e-5, np.r_[pos,.25*rot]))
            q = np.clip(q+step/max(1.,abs(step).max()/.15), *self.limits)
        raise PlanningError('IK did not converge within CAD limits')

    def check(self, q, objects, carried):
        if not np.isfinite(q).all() or np.any(q<self.limits[0]) or np.any(q>self.limits[1]):
            raise PlanningError('Joint outside CAD bounds')
        frames = self.frames(q)
        shapes = [transform(s,f) for s,f in zip(self.shapes,frames)]
        for i,j in self.axes:
            axis = separating_axis(shapes[i],shapes[j],self.axes[i,j])
            if axis is None:
                raise PlanningError(f'Cannot separate {LINKS[i]} and {LINKS[j]}')
            self.axes[i,j] = axis
        payload = None
        if carried:
            _, offset, size = carried
            payload = transform((CORNERS*size, BOX_AXES),mm(frames[-1],offset))
            for link, shape in zip(LINKS[:-2],shapes[:-2]):
                if separating_axis(shape,payload,[]) is None:
                    raise PlanningError(f'Payload conflicts with {link}')
        for name,(pose,size) in objects.items():
            target = transform((CORNERS*size, BOX_AXES),pose)
            for link, shape in zip(LINKS,shapes):
                if separating_axis(shape,target,[]) is None:
                    raise PlanningError(f'{name} conflicts with {link}')
            if payload and separating_axis(payload,target,[]) is None:
                raise PlanningError(f'Payload conflicts with {name}')
