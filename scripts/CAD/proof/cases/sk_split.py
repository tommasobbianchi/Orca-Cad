"""Split a line where it is clicked."""
import math

VERBS = ["sk_split"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [30, 0]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_split")
    app.click_world(10, 0, 0)

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 2 and abs(sum(length(x) for x in e) - 60) < 1e-3 else "got %s" % e
