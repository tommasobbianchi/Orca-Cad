"""Constraint: a point moves to the middle of the line."""
import math

VERBS = ["con_midpoint"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'point', 'p': [8, 9]}, {'type': 'line', 'p0': [-30, 0], 'p1': [20, 0]}]}]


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
    app.verb("con_midpoint")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if math.dist(e[0]["p"], [(e[1]["p0"][0] + e[1]["p1"][0]) / 2, (e[1]["p0"][1] + e[1]["p1"][1]) / 2]) < 1e-3 else "the relation does not hold: %s" % e
