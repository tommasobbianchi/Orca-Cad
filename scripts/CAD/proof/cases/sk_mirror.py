"""Mirror a line about an axis line."""
import math

VERBS = ["sk_mirror"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [0, -20], 'p1': [0, 20]}, {'type': 'line', 'p0': [-20, -5], 'p1': [-8, 10]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_mirror")
    app.click_world(0, 12, 0)
    app.click_world(-14, 2.5, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) == 3 and sorted((-p[0], p[1]) for p in (e[1]["p0"], e[1]["p1"])) == sorted((p[0], p[1]) for p in (e[2]["p0"], e[2]["p1"])) else "got %s" % e
