"""Fillet a corner with a typed radius."""
import math

VERBS = ["sk_fillet"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [0, 0]}, {'type': 'line', 'p0': [0, 0], 'p1': [0, 25]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_fillet")
    app.click_world(-15, 0, 0)
    app.click_world(0, 12, 0)
    app.call("ui.text", text="5")
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(of(e, "arc")) == 1 and abs(of(e, "arc")[0]["radius"] - 5) < 1e-3 and all(abs(length(x) - w) < 1e-3 for x, w in zip(of(e, "line"), (25, 20))) else "got %s" % e
