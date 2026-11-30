"""A polygon of 6 sides."""
from collections import Counter

VERBS = ["sk_polygon"]
SKETCH = True


def apply(app):
    app.verb("sk_polygon")
    app.click_world(0, 0, 0)
    app.click_world(25, 5, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 6}) else "drew %s, want %s" % (dict(got), {'line': 6})
