"""Linear array: pick the line, Enter makes the copies shown."""
import math

VERBS = ["sk_array"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_array")
    app.click_world(-5, -5, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) >= 2 and all(abs(length(x) - 30) < 1e-3 and abs(x["p0"][0] - e[0]["p0"][0]) < 1e-3 for x in e) and len({round(x["p0"][1], 3) for x in e}) == len(e) else "got %s" % e
