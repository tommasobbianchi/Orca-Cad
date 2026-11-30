"""Extend a line up to the next entity."""
import math

VERBS = ["sk_extend"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [-5, 0]}, {'type': 'line', 'p0': [10, -20], 'p1': [10, 20]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_extend")
    app.click_world(-8, 0, 0)

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 2 and abs(length(e[0]) - 40) < 1e-3 else "got %s" % e
