"""A polygon of 12 sides."""
from collections import Counter

VERBS = ["sk_poly_12"]
SKETCH = True


def apply(app):
    app.verb("sk_poly_12")
    app.click_world(0, 0, 0)
    app.click_world(25, 5, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 12}) else "drew %s, want %s" % (dict(got), {'line': 12})
