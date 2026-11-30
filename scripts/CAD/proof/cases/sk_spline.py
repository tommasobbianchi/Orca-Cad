"""A spline through four points."""
from collections import Counter

VERBS = ["sk_spline"]
SKETCH = True


def apply(app):
    app.verb("sk_spline")
    app.click_world(-30, -15, 0)
    app.click_world(-10, 10, 0)
    app.click_world(10, -10, 0)
    app.click_world(30, 15, 0)
    app.key("Return")
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'spline': 1}) else "drew %s, want %s" % (dict(got), {'spline': 1})
