"""Constraint: two points mirror across the X axis."""
import math

VERBS = ["con_symmetricaboutx"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'point', 'p': [5, -14]}, {'type': 'point', 'p': [11, 18]}]}]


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
    app.verb("con_symmetricaboutx")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(e[0]["p"][1] + e[1]["p"][1]) < 1e-3 and abs(e[0]["p"][0] - e[1]["p"][0]) < 1e-3 else "the relation does not hold: %s" % e
