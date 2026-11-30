"""A straight slot."""
from collections import Counter

VERBS = ["sk_slot"]
SKETCH = True


def apply(app):
    app.verb("sk_slot")
    app.click_world(-30, -15, 0)
    app.click_world(20, -15, 0)
    app.click_world(10, 0, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 2, 'arc': 2}) else "drew %s, want %s" % (dict(got), {'line': 2, 'arc': 2})
