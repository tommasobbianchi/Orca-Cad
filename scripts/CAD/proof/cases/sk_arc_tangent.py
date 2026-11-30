"""An arc tangent to the end of a line."""
from collections import Counter

VERBS = ["sk_arc_tangent"]
SKETCH = True
SHAPES = [{"entities": [{"type": "line", "p0": [-30, 0], "p1": [20, 0]}]}]


def apply(app):
    app.verb("sk_arc_tangent")
    app.click_world(20, 0, 0)
    app.click_world(30, 15, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'arc': 1}) else "drew %s, want %s" % (dict(got), {'arc': 1})
