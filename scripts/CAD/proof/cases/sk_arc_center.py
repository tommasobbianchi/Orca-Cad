"""An arc from its centre."""
from collections import Counter

VERBS = ["sk_arc_center"]
SKETCH = True


def apply(app):
    app.verb("sk_arc_center")
    app.click_world(0, 0, 0)
    app.click_world(20, 0, 0)
    app.click_world(0, 20, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'arc': 1}) else "drew %s, want %s" % (dict(got), {'arc': 1})
