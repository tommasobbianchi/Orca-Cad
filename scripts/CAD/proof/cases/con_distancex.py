"""Constraint: the typed horizontal distance holds."""
import math

VERBS = ["con_distancex"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'point', 'p': [-14, 5]}, {'type': 'point', 'p': [18, 11]}]}]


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
    app.verb("con_distancex")
    app.call("ui.text", text="20")
    app.key("Return")


def check(before, after):
    if len(after["constraints"]) <= len(before["constraints"]):
        return "no constraint was added"
    e = after["entities"]
    return None if abs(abs(e[1]["p"][0] - e[0]["p"][0]) - 20) < 1e-3 else "the relation does not hold: %s" % e
