"""Constraint: two circles share a centre."""
import math

VERBS = ["con_concentric"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'circle', 'center': [-8, 0], 'radius': 8}, {'type': 'circle', 'center': [6, 4], 'radius': 14}]}]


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
    app.verb("con_concentric")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if math.dist(e[0]["center"], e[1]["center"]) < 1e-3 else "the relation does not hold: %s" % e
