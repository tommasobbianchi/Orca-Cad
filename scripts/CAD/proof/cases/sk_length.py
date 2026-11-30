"""Type the length of a line."""
import math

VERBS = ["sk_length"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.click(0.9, 0.85)
    app.call("sketch_select", entities=[0])
    app.verb("sk_length")
    app.call("ui.text", text="25")
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if abs(length(e[0]) - 25) < 1e-3 else "got %s" % e
