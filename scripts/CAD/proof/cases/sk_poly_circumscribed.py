"""A pentagon circumscribed: the sides touch the circle through the second click."""
import math

VERBS = ["sk_poly_circumscribed"]
SKETCH = True


def apply(app):
    app.verb("sk_poly_5")
    app.key("Escape")
    app.verb("sk_poly_circumscribed")
    app.click_world(0, 0, 0)
    app.click_world(25, 5, 0)
    app.key("Escape")


def check(before, after):
    lines = [e for e in after["entities"] if e["type"] == "line" and not e.get("construction")]
    if len(lines) != 5:
        return "drew %d sides, want 5" % len(lines)
    got = [math.hypot((e["p0"][0] + e["p1"][0]) / 2, (e["p0"][1] + e["p1"][1]) / 2) for e in lines]
    want = math.hypot(25, 5)
    return None if all(abs(g - want) < 0.5 for g in got) else "got %s, want %.3f" % ([round(g, 3) for g in got], want)
