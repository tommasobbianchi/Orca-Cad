"""Offset a circle: click it, Enter takes the distance shown."""
import math

VERBS = ["sk_offset"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'circle', 'center': [0, 0], 'radius': 10}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_offset")
    app.click_world(10, 0, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(of(e, "circle")) == 2 and e[0]["center"] == e[1]["center"] and abs(e[1]["radius"] - e[0]["radius"]) > 0.5 else "got %s" % e
