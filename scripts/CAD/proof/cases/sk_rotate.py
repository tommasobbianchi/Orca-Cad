"""Rotate: pick the line, Enter applies the 45 degrees shown."""
import math

VERBS = ["sk_rotate"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_rotate")
    app.click_world(-5, -5, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 1 and abs(length(e[0]) - 30) < 1e-2 and abs(abs(e[0]["p1"][0] - e[0]["p0"][0]) - abs(e[0]["p1"][1] - e[0]["p0"][1])) < 1e-3 else "got %s" % e
