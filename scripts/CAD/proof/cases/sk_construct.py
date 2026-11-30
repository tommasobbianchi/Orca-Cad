"""Toggle construction on the selected entity."""
import math

VERBS = ["sk_construct"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_construct")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 1 and e[0]["construction"] and not b[0]["construction"] else "got %s" % e
