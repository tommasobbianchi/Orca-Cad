"""Split a body along the plane of a face picked on another body."""
VERBS = ['split']


def box(app, rect, h):
    s = app.sketch({"rect": rect})
    app.call("extrude", sketch=s, distance=h, boolean="new")


def fixture(app, w):
    box(app, [-w / 2, -20, w / 2, 20], 10)
    box(app, [100, -5, 110, 5], 4)


def apply(app):
    top = max((f for f in app.call("query_topology", body=1)["faces"] if f.get("normal", [0, 0, 0])[2] > 0.99),
              key=lambda f: f.get("area", 0))
    app.call("split", body=0, face_body=1, face=top["id"])
