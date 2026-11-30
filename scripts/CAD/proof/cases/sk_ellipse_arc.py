"""An elliptical arc."""
from collections import Counter

VERBS = ["sk_ellipse_arc"]
SKETCH = True


def apply(app):
    app.verb("sk_ellipse_arc")
    app.click_world(0, 0, 0)
    app.click_world(25, 0, 0)
    app.click_world(0, 12, 0)
    app.click_world(25, 0, 0)
    app.click_world(0, 12, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'ellipse_arc': 1}) else "drew %s, want %s" % (dict(got), {'ellipse_arc': 1})
