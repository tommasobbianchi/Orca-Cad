"""Constraint: a circle touches the line."""
import math

VERBS = ["con_tangent"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [30, 0]}, {'type': 'circle', 'center': [0, 12], 'radius': 8}]}]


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
    app.verb("con_tangent")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(abs(cross(D(e[0]), V(e[0]["p0"], e[1]["center"]))) * math.dist(e[0]["p0"], e[1]["center"]) - e[1]["radius"]) < 1e-3 else "the relation does not hold: %s" % e
