"""A point."""
from collections import Counter

VERBS = ["sk_point_t"]
SKETCH = True


def apply(app):
    app.verb("sk_point_t")
    app.click_world(10, 8, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'point': 1}) else "drew %s, want %s" % (dict(got), {'point': 1})
