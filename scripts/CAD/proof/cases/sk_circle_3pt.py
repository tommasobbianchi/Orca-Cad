"""A circle through three points."""
from collections import Counter

VERBS = ["sk_circle_3pt"]
SKETCH = True


def apply(app):
    app.verb("sk_circle_3pt")
    app.click_world(-30, -15, 0)
    app.click_world(20, -15, 0)
    app.click_world(10, 20, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'circle': 1}) else "drew %s, want %s" % (dict(got), {'circle': 1})
