"""GVI parts in assembly coordinates, millimetres."""

from pathlib import Path
import struct
import cadquery as cq
import numpy as np

L, W, H = 210, 135, 75
WALL, CORNER, BOTTOM = 2.8, 4, 2
CABLE, CABLE_Z, BEVEL = 35, 42, 1.5
VENT, VENT_H, VENT_STEP = 25, 6, 12
POST, PILOT, RISE = 6, 2.5, 6
PITCH_X, PITCH_Y = 68.85, 53.34
BOARD_CENTER = (-62, 35)
PLATE, LIP, LIP_WALL, LIP_GAP = 3.5, 3.5, 1.6, 0.4
HINGE_WIDTH, PIN, PLAY, GRIP = 20, 5, 0.25, 0.25
AXIS = W / 2 + 7
STATIONS = (-L * 0.32, L * 0.32)
TAB_WIDTH, TAB_LENGTH, TAB_THICK = 12, 16, 1.6
LATCH_GAP, LATCH_OVERLAP = 0.35, 0.75

SPAN, EYE, EDGE = 142, 36, 1.2
WINDOW, HEIGHT, RADIUS = 50, 38, 16
RIM, FACE, DEPTH, BACK = 5, 2, 6.5, 1.6
APERTURE, NOTCH = 16, 6.4
FIT, CLIP_WIDTH, CLIP_T, DETENT = 0.25, 8, 1, 0.4
ARM, ARM_THICK, HINGE_H, EAR_H = 145, 5.2, 9, 5.8
ARC_LEN, TIP_LEN = 32, 32
USB_HOLE_W, USB_HOLE_H, USB_WALL = 15, 8, 2
FRONT_PORT, TIP_PORT = 20, 11.5
WRAP, DROP, EAR_Y = 7, 22, 8
OUT = Path(__file__).parent / "output_stl"
WP = cq.Workplane


def block(x, y, z, a, b, h, r=0):
    p = WP().box(a, b, h, centered=(True, True, False))
    if r:
        p = p.edges("|Z").fillet(r)
    return p.translate((x, y, z))


def axle(x, y, z, r, length):
    return WP("YZ", origin=(x, y, z)).circle(r).extrude(length)


def profile(x, width, points):
    return (
        WP("YZ", origin=(x - width / 2, 0, 0)).polyline(points).close().extrude(width)
    )


def enclosure():
    base = block(0, 0, 0, L, W, H, CORNER).edges("<Z").fillet(BOTTOM)
    base = base.cut(block(0, 0, WALL, L - 2 * WALL, W - 2 * WALL, H, CORNER - WALL))
    base = base.cut(axle(-L / 2 - 1, 0, CABLE_Z, CABLE / 2, WALL + 2))
    base = base.cut(
        cq.Solid.makeCone(
            CABLE / 2 + BEVEL, CABLE / 2, BEVEL, (-L / 2, 0, CABLE_Z), (1, 0, 0)
        )
    )
    for i in (-1, 0, 1):
        base = base.cut(
            WP("YZ", origin=(L / 2 - WALL - 1, 0, CABLE_Z + i * VENT_STEP))
            .slot2D(VENT, VENT_H)
            .extrude(WALL + 2)
        )
    for dx in (-1, 1):
        for dy in (-1, 1):
            x, y = BOARD_CENTER
            base = base.union(
                WP(origin=(x + dx * PITCH_X / 2, y + dy * PITCH_Y / 2, WALL))
                .circle(POST / 2)
                .circle(PILOT / 2)
                .extrude(RISE)
            )
    lid = block(0, 0, H, L, W, PLATE, CORNER).edges(">Z").fillet(BOTTOM)
    a, b = L - 2 * (WALL + LIP_GAP), W - 2 * (WALL + LIP_GAP)
    lip = block(0, 0, H - LIP, a, b, LIP, 3).edges("<Z").chamfer(0.65)
    lid = lid.union(
        lip.cut(
            block(0, 0, H - LIP - 1, a - 2 * LIP_WALL, b - 2 * LIP_WALL, LIP + 2, 1.4)
        )
    )
    for x in STATIONS:
        # Open C bearing with a narrower entry throat.
        half = HINGE_WIDTH / 2
        r = PIN / 2
        bearing = axle(x - half, AXIS, H, r + 2, HINGE_WIDTH)
        bearing = bearing.union(
            block(x, (AXIS + W / 2) / 2, H - r - 2, HINGE_WIDTH, AXIS - W / 2, 2)
        )
        bearing = bearing.cut(axle(x - half - 1, AXIS, H, r + PLAY, HINGE_WIDTH + 2))
        bearing = bearing.cut(block(x, AXIS, H, HINGE_WIDTH + 2, PIN - 2 * GRIP, r + 3))
        base = base.union(bearing)
        lid = lid.union(
            axle(x - half - PLAY - 2, AXIS, H, r, HINGE_WIDTH + 2 * PLAY + 4)
        )
        for sign in (-1, 1):
            pos = x + sign * (half + PLAY + 2)
            cheek = block(pos, (AXIS + W / 2) / 2, H, 4, AXIS - W / 2, PLATE)
            lid = lid.union(cheek.union(axle(pos - 2, AXIS, H, PLATE, 4)))
        front = -W / 2
        y = front - 2 - LATCH_GAP
        z = H - TAB_LENGTH
        base = base.union(
            profile(
                x,
                TAB_WIDTH + 2,
                [
                    (front, z + 3),
                    (front - 2, z + 3),
                    (front - 2, z + 4),
                    (front, z + 7),
                ],
            )
        )
        tab = profile(
            x,
            TAB_WIDTH,
            [
                (front, H + 2),
                (front, H),
                (y, H),
                (y, z + 3 - PLAY),
                (front - 2 + LATCH_OVERLAP, z + 3 - PLAY),
                (front - 2 + LATCH_OVERLAP, z + 2),
                (y, z),
                (y - TAB_THICK, z),
                (y - TAB_THICK, H + 2),
            ],
        )
        lid = lid.union(tab)
    # Nominal equipment envelopes, with a loose packing pad under the battery.
    equipment = [
        block(0, -28.4, 10, 150, 72, 28),
        block(38, 37, WALL, 123, 28, 10),
        block(*BOARD_CENTER, WALL + RISE, PITCH_X, PITCH_Y, 2),
    ]
    for i, item in enumerate(equipment):
        for other in [base, lid, *equipment[:i]]:
            assert item.intersect(other).val().Volume() < 1e-6, "equipment interference"
    for angle in (5, 15, 25, 45, 90, 105):
        opened = lid.rotate((0, AXIS, H), (1, AXIS, H), -angle)
        assert base.intersect(opened).val().Volume() < 1e-6, "hinge interference"
    return base, lid


def ribbon(length, h0, h1, port=None):
    """Side silhouette in YZ, with tangent transitions into the USB lands."""
    t = ARM_THICK
    pad = USB_HOLE_H + 2 * USB_WALL
    assert USB_WALL >= 1.5
    if port is None:
        stations = [(0, h0), (length, h1)]
    else:
        half = USB_HOLE_W / 2 + USB_WALL + 1
        assert half < port <= length - half
        stations = [(0, h0), (port - half, pad), (port + half, pad), (length, h1)]

    side = WP("YZ", origin=(-t / 2, 0, 0)).moveTo(h0 / 2, 0)
    for sign in (1, -1):
        for (z, h), (end, height) in zip(stations, stations[1:]):
            a, b = sign * h / 2, sign * height / 2
            mid = (z + end) / 2
            if a == b:
                side = side.lineTo(b, end)
            else:
                side = side.bezier([(a, mid), (b, mid), (b, end)], includeCurrent=True)
        if sign == 1:
            side = side.lineTo(-h1 / 2, length)
            stations.reverse()
    arm = side.close().extrude(t).faces("|X").edges("not |Y").fillet(EDGE)
    if port is not None:
        cutter = block(0, 0, port - USB_HOLE_W / 2, t + 2, USB_HOLE_H, USB_HOLE_W)
        before = arm.val().Volume()
        arm = arm.cut(cutter)
        assert np.isclose(before - arm.val().Volume(), t * USB_HOLE_H * USB_HOLE_W)
    return arm


def temple(sign):
    # Bend in a tilted plane, then a straight tip so both plugs pass normally.
    straight = ARM - ARC_LEN - TIP_LEN
    offset = np.hypot(WRAP, DROP)
    low, high = 0, np.pi / 2
    for _ in range(40):
        angle = (low + high) / 2
        radius = ARC_LEN / angle
        if radius * (1 - np.cos(angle)) + TIP_LEN * np.sin(angle) < offset:
            low = angle
        else:
            high = angle
    direction = cq.Vector(-sign * WRAP, -DROP, 0).normalized()
    axis = cq.Vector(0, 0, 1).cross(direction)
    origin = cq.Vector(0, 0, straight)
    end = origin + direction * (radius * (1 - np.cos(angle))) + cq.Vector(0, 0, radius * np.sin(angle))
    arc = cq.Edge.makeTangentArc(origin, (0, 0, 1), end)
    assert np.isclose(arc.Length(), ARC_LEN)
    section = WP(origin=origin).rect(ARM_THICK, EAR_H).val()
    section = section.fillet2D(EDGE, section.Vertices())
    bend = WP(obj=section).toPending().sweep(arc)
    front = ribbon(straight, HINGE_H, EAR_H, FRONT_PORT if sign > 0 else None)
    tip = ribbon(TIP_LEN, EAR_H, USB_HOLE_H + 2 * USB_WALL if sign > 0 else EAR_H,
                 TIP_LEN - TIP_PORT if sign > 0 else None)
    tip = tip.edges(">Z").fillet(1)
    tip = tip.rotate((0, 0, 0), axis, np.degrees(angle)).translate(end)
    return front.union(bend).union(tip)


def glasses():
    seat = FACE + DEPTH
    rear = seat + BACK

    def panel(x, thickness):
        return (
            block(x, 0, 0, WINDOW + 2 * RIM, HEIGHT + 2 * RIM, thickness, RADIUS + RIM)
            .edges("not |Z")
            .fillet(EDGE)
        )

    curve = WP().moveTo(-18, 6).threePointArc((0, 11), (18, 6)).wire().val()
    bridge = (
        WP(cq.Plane(origin=(-18, 6, 3.8), normal=curve.tangentAt(0)))
        .circle(3.5)
        .sweep(curve)
    )
    frame = panel(EYE, rear).union(bridge).union(panel(-EYE, 5.5))
    cx = SPAN / 2 - ARM_THICK / 2
    for sign in (-1, 1):
        arm = temple(sign).translate((sign * cx, EAR_Y, rear - 5))
        link = block(sign * (SPAN / 2 - 8), EAR_Y, 1, 16, 11, 9, 4)
        frame = frame.union(link.edges("not |Z").fillet(EDGE)).union(arm)
    frame = frame.cut(block(EYE, 0, FACE, WINDOW, HEIGHT, rear, RADIUS))
    frame = frame.cut(WP(origin=(EYE, 0, -1)).circle(APERTURE / 2).extrude(FACE + 2))
    cover = block(EYE, 0, seat, WINDOW - 2 * FIT, HEIGHT - 2 * FIT, BACK, RADIUS - FIT)
    # Cantilever hooks on both long edges seat in recessed pockets.
    for sign in (-1, 1):
        edge = HEIGHT / 2
        p = edge - FIT
        hook = [
            (p - CLIP_T, seat + 0.2),
            (p, seat + 0.2),
            (p, seat - 3),
            (edge + DETENT, seat - 3.4),
            (edge + DETENT, seat - 4),
            (p, seat - 5),
            (p - CLIP_T, seat - 5),
        ]
        cover = cover.union(profile(EYE, CLIP_WIDTH, [(sign * y, z) for y, z in hook]))
        frame = frame.cut(
            block(
                EYE,
                sign * edge,
                seat - 5 - FIT,
                CLIP_WIDTH + 2 * FIT,
                2 * (DETENT + FIT),
                2 + 2 * FIT,
            )
        )
    notch = block(EYE + WINDOW / 2 - 2, EAR_Y, seat - 3, 8, NOTCH, 8)
    return frame.cut(notch), cover.cut(notch)


def check(path):
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    assert n and len(data) == 84 + 50 * n
    triangles = np.frombuffer(data, dtype="3f4,(3,3)f4,u2", offset=84)["f1"].astype(
        float
    )
    lo, hi = triangles.min((0, 1)), triangles.max((0, 1))
    print(
        path.name,
        n,
        "triangles, mm",
        lo.round(3),
        hi.round(3),
        "size",
        (hi - lo).round(3),
        flush=True,
    )
    a, b, c = triangles.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    assert np.all(np.linalg.norm(normals, axis=1) > 0), "degenerate face"
    assert (normals * a).sum() > 0, "inverted mesh"
    # Each directed edge occurs once, with a reverse mate. Vertex links must be single cycles.
    links = {}
    for tri in triangles:
        x, y, z = map(tuple, tri)
        for i, j, k in ((x, y, z), (y, z, x), (z, x, y)):
            ring = links.setdefault(i, {})
            assert j not in ring, "duplicate edge"
            ring[j] = k
    for ring in links.values():
        start = v = next(iter(ring))
        while v in ring:
            v = ring.pop(v)
        assert v == start and not ring, "open or nonmanifold vertex"
    print("Watertight manifold", flush=True)


def build():
    OUT.mkdir(exist_ok=True)
    for make, names in [
        (enclosure, ("enclosure_base", "enclosure_lid")),
        (glasses, ("glasses_frame", "camera_cover_right")),
    ]:
        first, second = make()
        assert first.intersect(second).val().Volume() < 1e-6, "assembly interference"
        for part, name in zip((first, second), names):
            assert part.val().isValid() and len(part.solids().vals()) == 1, name
            path = OUT / f"gvi_{name}.stl"
            part.val().exportStl(
                str(path),
                tolerance=0.025,
                angularTolerance=0.12,
                relative=False,
                ascii=False,
            )
            check(path)


if __name__ == "__main__":
    build()
