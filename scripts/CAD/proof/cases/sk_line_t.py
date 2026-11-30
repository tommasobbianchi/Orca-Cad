"""A line from two clicks."""
from collections import Counter

VERBS = ["sk_line_t"]
SKETCH = True


def apply(app):
    app.verb("sk_line_t")
    app.click_world(-30, -15, 0)
    app.click_world(20, 18, 0)
    app.key("Escape")


def check(before, after):
    got = Counter(e["type"] for e in after["entities"][len(before["entities"]):] if not e.get("construction"))
    return None if got == Counter({'line': 1}) else "drew %s, want %s" % (dict(got), {'line': 1})
