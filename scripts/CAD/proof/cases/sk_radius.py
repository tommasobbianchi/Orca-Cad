"""Type the diameter of a circle."""
import math

VERBS = ["sk_radius"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'circle', 'center': [0, 0], 'radius': 8}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.click(0.9, 0.85)
    app.call("sketch_select", entities=[0])
    app.verb("sk_radius")
    app.call("ui.text", text="30")
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if abs(e[0]["radius"] - 15) < 1e-3 else "got %s" % e
