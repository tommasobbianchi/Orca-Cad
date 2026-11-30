"""Constraint: two points mirror across the third pick, a line."""
import math

VERBS = ["con_symmetric"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'point', 'p': [-14, 5]}, {'type': 'point', 'p': [18, 11]}, {'type': 'line', 'p0': [0, -20], 'p1': [0, 20]}]}]


def V(a, b):
    return (b[0] - a[0], b[1] - a[1])


def D(e):
    return V(e["p0"], e["p1"])


def cross(a, b):
    return (a[0] * b[1] - a[1] * b[0]) / (math.hypot(*a) * math.hypot(*b))


def dot(a, b):
    return (a[0] * b[0] + a[1] * b[1]) / (math.hypot(*a) * math.hypot(*b))


def apply(app):
    app.call("sketch_select", entities=[0, 1, 2])
    app.verb("con_symmetric")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(cross(D(e[2]), V(e[0]["p"], e[1]["p"])) - 0) > 0.999 and abs(cross(D(e[2]), V(e[2]["p0"], e[0]["p"])) * math.dist(e[2]["p0"], e[0]["p"]) + cross(D(e[2]), V(e[2]["p0"], e[1]["p"])) * math.dist(e[2]["p0"], e[1]["p"])) < 1e-2 else "the relation does not hold: %s" % e
