"""A tilted rectangle from three clicks."""
from collections import Counter

VERBS = ["sk_rect_oblique"]
SKETCH = True


def apply(app):
    app.verb("sk_rect_oblique")
    app.click_world(-30, -15, 0)
    app.click_world(20, -5, 0)
    app.click_world(10, 20, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 4}) else "drew %s, want %s" % (dict(got), {'line': 4})
