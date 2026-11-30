"""Delete the selected entity."""
import math

VERBS = ["sk_delete"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}, {'type': 'line', 'p0': [-20, 10], 'p1': [10, 10]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_delete")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 1 and e[0]["p0"] == b[1]["p0"] else "got %s" % e
