"""A pentagon by one edge: the two clicks are the ends of a side."""
import math

VERBS = ["sk_poly_edge"]
SKETCH = True


def apply(app):
    app.verb("sk_poly_5")
    app.key("Escape")
    app.verb("sk_poly_edge")
    app.click_world(0, 0, 0)
    app.click_world(25, 5, 0)
    app.key("Escape")


def check(before, after):
    lines = [e for e in after["entities"] if e["type"] == "line" and not e.get("construction")]
    if len(lines) != 5:
        return "drew %d sides, want 5" % len(lines)
    got = [math.dist(e["p0"], e["p1"]) for e in lines]
    want = math.hypot(25, 5)
    return None if all(abs(g - want) < 0.5 for g in got) else "got %s, want %.3f" % ([round(g, 3) for g in got], want)
