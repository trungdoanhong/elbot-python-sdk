"""Reproducible workspace obstruction for the CAD S-5 model only."""
from math import cos, sin

GOAL = [0.90, 0., 0., 0., 0., 0.]
MID = [x / 2 for x in GOAL]
CENTER = [-0.6196*cos(MID[0]), -0.6196*sin(MID[0]), 0.596]
RADIUS = 0.045
OBJECT = 'elbot_test_sphere'


def interpolate(a, b, fraction):
    return [x + fraction * (y-x) for x, y in zip(a, b)]
