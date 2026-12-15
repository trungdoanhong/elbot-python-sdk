"""Sphere test counterpart using a 65 mm box and the local bounded planner."""
from math import cos, sin
from elbot_moveit import Elbot, PlanningError


def run():
    with Elbot() as arm:
        arm.add_box('block', (-.62*cos(.45), -.62*sin(.45), .596), (.065,)*3)
        target = (.90, 0, 0, 0, 0, 0)
        try:
            arm.plan_joints(target, detour=False)
        except PlanningError as exc:
            print('Direct path rejected', exc)
        else:
            raise RuntimeError('Expected obstruction')
        plan = arm.plan_joints(target)
        print(f'{plan.planner} | {len(plan.positions)} samples | {plan.duration:.3f} s')
        arm.execute(plan)
        print('Final joints', arm.joints)
        return plan


if __name__ == '__main__':
    run()
