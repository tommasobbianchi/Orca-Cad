"""Constraint: the typed angle holds between two lines."""
import math

VERBS = ["con_angle"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, -10], 'p1': [20, -10]}, {'type': 'line', 'p0': [-25, 10], 'p1': [20, 22]}]}]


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
    app.verb("con_angle")
    app.call("ui.text", text="30")
    app.key("Return")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(math.degrees(math.acos(min(1.0, abs(dot(D(e[0]), D(e[1])))))) - 30) < 1e-2 else "the relation does not hold: %s" % e
