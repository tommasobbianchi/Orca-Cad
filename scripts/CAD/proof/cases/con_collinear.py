"""Constraint: the second line lands on the first."""
import math

VERBS = ["con_collinear"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, -10], 'p1': [20, -10]}, {'type': 'line', 'p0': [25, 5], 'p1': [40, 12]}]}]


def V(a, b):
    return (b[0] - a[0], b[1] - a[1])


def D(e):
    return V(e["p0"], e["p1"])


def cross(a, b):
    return (a[0] * b[1] - a[1] * b[0]) / (math.hypot(*a) * math.hypot(*b))


def dot(a, b):
    return (a[0] * b[0] + a[1] * b[1]) / (math.hypot(*a) * math.hypot(*b))


def apply(app):
    app.call("sketch_select", entities=[0, 1])
    app.verb("con_collinear")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(cross(D(e[0]), D(e[1]))) < 1e-4 and abs(cross(D(e[0]), V(e[0]["p0"], e[1]["p0"]))) < 1e-4 else "the relation does not hold: %s" % e
