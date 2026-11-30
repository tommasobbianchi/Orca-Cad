"""Fix a line where it is."""
import math

VERBS = ["con_fix"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("con_fix")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if e[0]["p0"] == b[0]["p0"] and len(after["constraints"]) > len(before["constraints"]) else "got %s" % e
