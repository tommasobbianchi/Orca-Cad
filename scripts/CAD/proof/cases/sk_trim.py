"""Trim the part of a line past a crossing."""
import math

VERBS = ["sk_trim"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-30, 0], 'p1': [30, 0]}, {'type': 'line', 'p0': [0, -20], 'p1': [0, 20]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_trim")
    app.click_world(20, 0, 0)

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 2 and sorted(round(length(x), 3) for x in e) == [30.0, 40.0] else "got %s" % e
