"""Polar array: pick two circles, Enter makes the copies shown around their middle."""
import math

VERBS = ["sk_array_polar"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'circle', 'center': [-20, 0], 'radius': 4}, {'type': 'circle', 'center': [20, 6], 'radius': 3}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.call("sketch_select", entities=[0])
    app.verb("sk_array_polar")
    app.click_world(-16, 0, 0)
    app.click_world(23, 6, 0)
    app.key("Return")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if len(e) >= 4 and sorted({x["radius"] for x in e}) == [3.0, 4.0] and len({(round(x["center"][0], 2), round(x["center"][1], 2)) for x in e}) >= 4 else "got %s" % e
