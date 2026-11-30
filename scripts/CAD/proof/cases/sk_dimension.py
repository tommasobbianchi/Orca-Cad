"""Dimension a line: click it, set the quote down, type the value."""
import math

VERBS = ["sk_dimension"]
SKETCH = True
SHAPES = [{"entities": [{'type': 'line', 'p0': [-20, -5], 'p1': [10, -5]}]}]


def of(es, t):
    return [e for e in es if e["type"] == t]


def length(e):
    return math.dist(e["p0"], e["p1"])


def apply(app):
    app.verb("sk_dimension")
    app.click_world(-5, -5, 0)
    app.click_world(-5, -18, 0)
    app.call("ui.text", text="45")
    app.key("Return")
    app.key("Escape")

def check(before, after):
    b, e = before["entities"], after["entities"]
    return None if abs(length(e[0]) - 45) < 1e-3 and len(after["constraints"]) > len(before["constraints"]) else "got %s" % e
