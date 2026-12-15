"""Bounded, simulation-only S-5 motion and virtual workpiece handling."""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import numpy as np
from .kinematics import Model, PlanningError, box, vector, mm, rotation, quaternion


@dataclass(frozen=True)
class Plan:
    positions: tuple
    times: tuple
    scene: int
    planner: str

    @property
    def duration(self):
        return self.times[-1]


def coords(v):
    return tuple(map(float,v))


class Elbot:
    """Coordinates are in base_link, metres and radians. Never opens a hardware channel."""

    def __init__(self, *, simulation=True, description=None, backend='offline'):
        if simulation is not True or backend not in ('offline', 'moveit'):
            raise ValueError('Only offline and isolated MoveIt simulation are supported')
        folder = description or os.environ.get('ELBOT_DESCRIPTION')
        if not folder:
            try:
                from ament_index_python.packages import get_package_share_directory
                folder = get_package_share_directory('elbot_s5_description')
            except ImportError as exc:
                raise ValueError('Set ELBOT_DESCRIPTION to the local model directory') from exc
        self._model = Model(Path(folder))
        self._objects = {}
        self._carried = None
        self._revision = 0
        self._pending = None
        self._q = np.zeros(6)
        self._closed = False
        self._ros = None
        if backend == 'moveit':
            from .ros import MoveIt
            self._ros = MoveIt(Path(folder))
        try:
            if self._ros:
                self._q = np.array(self._ros.joints())
            self._model.check(self._q, {}, None)
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        if not self._closed and self._ros:
            self._ros.close()
        self._closed = True

    def _active(self):
        if self._closed:
            raise PlanningError('Simulation session closed')

    @property
    def joints(self):
        return coords(self._q)

    @property
    def pose(self):
        t = self._model.frames(self._q)[-1]
        return coords(t[:3,3]), quaternion(t[:3,:3])

    @property
    def holding(self):
        return self._carried[0] if self._carried else None

    def box_pose(self, name):
        self._active()
        if name == self.holding and self._carried:
            pose = mm(self._model.frames(self._q)[-1],self._carried[1])
        else:
            pose = self._objects[name][0]
            if self._ros:
                pose = self._ros.world_box(name)
        return coords(pose[:3,3]), quaternion(pose[:3,:3])

    def _change(self, name, objects, carried):
        self._active()
        self._model.check(self._q,objects,carried)
        if self._ros:
            try:
                self._ros.change(name, objects, carried, self._carried)
            except BaseException:
                self.close()
                raise
        self._objects, self._carried = objects, carried
        self._revision += 1
        self._pending = None

    def add_box(self, name, position, size):
        if not isinstance(name,str) or not re.fullmatch('[a-zA-Z][a-zA-Z0-9_]{0,63}',name):
            raise ValueError('Use an ASCII object name')
        if name in self._objects or name == self.holding:
            raise ValueError('Duplicate object')
        self._change(name, {**self._objects, name: box(position,size)}, self._carried)

    def remove_box(self, name):
        objects = self._objects.copy()
        del objects[name]
        self._change(name, objects, self._carried)

    def close_gripper(self, name):
        """Latch a virtual box when tool0 is within 5 mm of its top centre."""
        if self._carried:
            raise PlanningError('Already holding a box')
        objects = self._objects.copy()
        pose, size = objects.pop(name)
        tip = self._model.frames(self._q)[-1]
        pickup = pose[:3,3]+pose[:3,2]*size[2]/2
        if np.linalg.norm(tip[:3,3]-pickup) > .005:
            raise PlanningError('Tool is outside the pickup window')
        self._change(name,objects,(name,mm(np.linalg.inv(tip),pose),size))

    def open_gripper(self):
        """Release at the current pose. No gravity model."""
        self._active()
        if self._carried:
            name, offset, size = self._carried
            pose = mm(self._model.frames(self._q)[-1],offset)
            self._change(name,{**self._objects,name:(pose,size)},None)

    def _sample(self, via):
        positions = [self.joints]
        times = [0.]
        for a,b in zip(via,via[1:]):
            span = float(np.max(np.abs(b-a)))
            if span < 1.e-10:
                continue
            # Quintic interpolation has bounded analytical peak velocity and acceleration.
            duration = max(1.875*span/.45, math.sqrt(5.774*span/.9))
            count = max(2, math.ceil(duration/.04), math.ceil(1.875*span/.009))
            t0 = times[-1]
            for i in range(1,count+1):
                u = i/count
                q = b if i == count else a+(b-a)*(u**3*(10-15*u+6*u*u))
                self._model.check(q,self._objects,self._carried)
                positions.append(coords(q))
                times.append(t0+u*duration)
        return Plan(tuple(positions), tuple(times), self._revision, 'local-quintic')

    def plan_joints(self, angles, *, detour=True):
        self._active()
        self._pending = None
        goal = vector(angles,6)
        for q in (self._q,goal):
            self._model.check(q,self._objects,self._carried)
        if self._ros:
            if not detour:
                raise ValueError('detour=False is available only in the local planner')
            plan = self._ros.plan(self.joints,coords(goal),self._revision)
        else:
            try:
                plan = self._sample([self._q,goal])
            except PlanningError:
                if not detour:
                    raise
                plan = None
                for axis in (1,2,0,4):
                    for amount in (.16,-.16,.32,-.32,.48,-.48):
                        offset = np.eye(6)[axis]*amount
                        try:
                            plan = self._sample([self._q,self._q+offset,goal+offset,goal])
                            break
                        except PlanningError:
                            continue
                    if plan is not None:
                        break
                if plan is None:
                    raise PlanningError('No valid sampled detour found')
        self._pending = plan
        return plan

    def execute(self, plan):
        self._active()
        if not isinstance(plan,Plan) or plan is not self._pending or plan.scene != self._revision:
            raise PlanningError('Plan expired or belongs to another session')
        self._pending = None
        if self._ros:
            try:
                def check(q):
                    self._model.check(np.asarray(q), self._objects, self._carried)
                self._q = np.array(self._ros.execute(plan, check))
                check(self._q)
            except BaseException:
                self.close()
                raise
        else:
            for q in plan.positions:
                self._q = np.asarray(q)
        return plan

    def move_joints(self, angles, **options):
        return self.execute(self.plan_joints(angles, **options))

    def move_to(self, x, y, z, *, xyzw=None):
        """Cartesian target, not a straight-line interpolation. Default: hold orientation."""
        self._active()
        xyz = vector([x,y,z],3)
        orient = self._model.frames(self._q)[-1][:3,:3] if xyzw is None else rotation(xyzw)
        q = self._model.ik(self._q,xyz,orient)
        return self.move_joints(q)

    def pick(self, name):
        if self._carried:
            raise PlanningError('Already holding a box')
        pose, size = self._objects[name]
        self.move_to(*(pose[:3,3]+pose[:3,2]*size[2]/2))
        self.close_gripper(name)

    def place(self, position):
        if not self._carried:
            raise PlanningError('Nothing to place')
        offset = self._carried[1]
        target = vector(position,3)-self._model.frames(self._q)[-1][:3,:3].dot(offset[:3,3])
        self.move_to(*target)
        self.open_gripper()
