"""Type the angle between two lines."""
import math

VERBS = ["sk_angdist"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, -10], 'p1': [20, -10]}, {'type': 'line', 'p0': [-25, 10], 'p1': [20, 22]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.click(0.9, 0.85)
    app.call("sketch_select", entities=[0, 1])
    app.verb("sk_angdist")
    app.call("ui.text", text="30")
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if abs(abs(math.degrees(math.atan2(*reversed([p1 - p0 for p0, p1 in zip(e[1]["p0"], e[1]["p1"])])) - math.atan2(*reversed([p1 - p0 for p0, p1 in zip(e[0]["p0"], e[0]["p1"])])))) - 30) < 1e-2 else "got %s" % e
