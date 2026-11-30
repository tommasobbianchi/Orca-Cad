"""Scale: pick the line, Enter applies the factor of 2 shown."""
import math

VERBS = ["sk_scale"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_scale")
    app.click_world(-5, -5, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 1 and abs(length(e[0]) - 60) < 1e-3 else "got %s" % e
