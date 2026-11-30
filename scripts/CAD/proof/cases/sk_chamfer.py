"""Chamfer a corner with a typed distance."""
import math

VERBS = ["sk_chamfer"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [0, 0]}, {'type': 'line', 'p0': [0, 0], 'p1': [0, 25]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_chamfer")
    app.click_world(-15, 0, 0)
    app.click_world(0, 12, 0)
    app.call("ui.text", text="5")
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(of(e, "line")) == 3 and sorted(round(length(x), 2) for x in of(e, "line")) == [7.07, 20.0, 25.0] else "got %s" % e
