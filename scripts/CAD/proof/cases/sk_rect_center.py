"""A rectangle from its centre and a corner."""
from collections import Counter

VERBS = ["sk_rect_center"]
SKETCH = True


def apply(app):
    app.verb("sk_rect_center")
    app.click_world(0, 0, 0)
    app.click_world(20, 15, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 4}) else "drew %s, want %s" % (dict(got), {'line': 4})
