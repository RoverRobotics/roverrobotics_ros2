#!/usr/bin/env python3
"""Generate rover_proving_ground.sdf, rover_sidewalk.sdf and zones.yaml.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package
(the Rover Robotics logo placed by logo.py is (c) Rover Robotics; see worlds/ATTRIBUTION.md).

    python3 gen_assets.py   # textures and markers (once)
    python3 gen_worlds.py   # worlds, merged meshes, spawn zones (also warehouse.sdf and pro_climb.sdf)
    python3 check.py        # CI: the committed files match a fresh build (both scripts take --out DIR)

All geometry is built from SDF primitives and generated OBJ meshes. Collisions are boxes, cylinders and
spheres, except the rubble and gravel lanes, which collide as one triangle mesh each. Visuals of the
static parts are merged into one mesh per material and model (sdfgen.Model). Requirements:
requirements.txt (numpy, OpenCV with aruco, Pillow and the DejaVu Sans Bold font).
"""

import math
import os

import numpy as np

import logo
from paths import OUT_WORLDS
from sdfgen import (Batch, Floors, M, MARKER_URI, Mesh, Model, add_slope, box_inertia, dyn_box, dyn_cyl, f, ground,
                    point_light, pose_str, rpy_of, slope_curb, surface, textured, world_header)
import spec

WORLDS = OUT_WORLDS
PI = math.pi
DEG = PI / 180.0
DESC = {
    'rover_proving_ground': 'Rover Land proving ground: mobility course (ramps, stairs, steps, curbs, gaps, rubble,\n'
                            '  gravel, side slopes, corridor, low-friction, wet and high-friction floors, thresholds), apartment, warehouse\n'
                            '  with loading dock, humanoid walkways, docking stations with fiducials, a drone pad and a farm\n'
                            '  (crop rows, corn, apple orchard, strawberry beds, vineyard, pickable fruit).',
    'rover_sidewalk': 'Sidewalk: a street block with footpaths, curbs and curb ramps, crosswalks, a traffic island,\n'
                      '  driveway, plaza ramp, berm, street furniture, bus stop, parked cars and walking pedestrians;\n'
                      '  a row of shops with pickup points, houses with porches and doorstep drop points, signalised\n'
                      '  crossings and scripted traffic (scripts/city_traffic.py, worlds/city_traffic.yaml).',
}

ZONES = {}          # world -> list of (name, x, y, z, yaw, description)
MARKER_TABLE = []   # (world, family, id, size_m, where)


def zone(world, name, x, y, z, yaw, desc):
    ZONES.setdefault(world, []).append((name, x, y, z, yaw, desc))


def unit_quads():
    """Shared unit quads: facing +x (signs, wall markers) and facing +z (floor markers)."""
    m = Mesh()
    m.quad((0, 0, 0), (0, 1, 0), (0, 0, 1), 1.0, 1.0)
    qx = m.write('unit_quad_x')
    m = Mesh()
    m.quad((0, 0, 0), (1, 0, 0), (0, 1, 0), 1.0, 1.0)
    qz = m.write('unit_quad_z')
    return qx, qz


QX, QZ = unit_quads()


def quad_visual(model, uri, mat, pose, w, h, name=None):
    nm = model._name('quad', name)
    model.items.append('<visual name="%s"><pose>%s</pose><geometry><mesh><uri>%s</uri><scale>1 %s %s</scale>'
                       '</mesh></geometry>%s<cast_shadows>false</cast_shadows></visual>'
                       % (nm, pose_str(pose), uri, f(w), f(h), mat))


def floor_quad_visual(model, uri, mat, pose, w, h, name=None):
    nm = model._name('fquad', name)
    model.items.append('<visual name="%s"><pose>%s</pose><geometry><mesh><uri>%s</uri><scale>%s %s 1</scale>'
                       '</mesh></geometry>%s<cast_shadows>false</cast_shadows></visual>'
                       % (nm, pose_str(pose), uri, f(w), f(h), mat))


def sign(models, name, tex, x, y, yaw, height=1.1, w=0.6, h=0.3):
    """Sign plate facing heading `yaw` (its readable side points along yaw)."""
    m = Model('sign_' + name, (x, y, 0, 0, 0, yaw))
    m.cyl((-0.03, 0, height / 2), 0.025, height, M['pole'])
    m.box((-0.012, 0, height + h / 2), (0.02, w + 0.04, h + 0.04), M['white'], collide=False)   # pole collides
    quad_visual(m, QX, textured('signs/sign_' + tex + '.png', 0.6), (0.0, 0, height + h / 2), w, h)
    models.append(m)


def wall_marker(model, world, family, mid, black, pos, yaw, where, plate=True):
    """Marker on a vertical face, readable side along yaw. black = black-square side (m). Every marker carries
    the Rover Robotics logo on its white plate, below the marker and outside its quiet zone."""
    cells = 6 if family == 'aruco_4x4_50' else 8
    total = black * (cells + 2) / cells
    name = '%s_id%d' % (family, mid)
    x, y, z = pos
    c, s = math.cos(yaw), math.sin(yaw)
    lw = 0.9 * total
    lh = lw / logo.H_ASPECT
    if plate:
        ph = total + 0.02 + lh + 0.015
        model.box((x - 0.006 * c, y - 0.006 * s, z + (total + 0.02) / 2 - ph / 2), (0.01, total + 0.02, ph),
                  M['white'], rpy=(0, 0, yaw), collide=False)
    quad_visual(model, QX, textured(name + '.png', 0.7, uri=MARKER_URI),
                (x, y, z, 0, 0, yaw), total, total)
    logo.wall_logo(model, (x, y, z - total / 2 - 0.0075 - lh / 2), yaw, lw, 'horizontal',
                   name='%s_logo' % name)
    MARKER_TABLE.append((world, family, mid, black, where))


def floor_marker(model, world, tex, black_desc, pos, total, where, entries, logo_at='south'):
    """Flat marker facing up. logo_at: 'south' / 'east' places the Rover Robotics logo next to it (outside the
    quiet zone, same height), None for no logo (the drone pad has its own)."""
    quad = Model._name(model, 'fm', None)
    model.items.append('<visual name="%s"><pose>%s</pose><geometry><mesh><uri>%s</uri><scale>%s %s 1</scale>'
                       '</mesh></geometry>%s<cast_shadows>false</cast_shadows></visual>'
                       % (quad, pose_str(pos), QZ, f(total), f(total), textured(tex, 0.7, uri=MARKER_URI)))
    if logo_at:
        lw = 0.9 * total
        lh = lw / logo.H_ASPECT
        x, y, z = pos
        lp = ((x, y - total / 2 - 0.006 - lh / 2, z + 0.0004) if logo_at == 'south'
              else (x + total / 2 + 0.006 + lw / 2, y, z + 0.0004))
        logo.floor_logo(model, lp, 0.0, lw, 'horizontal', name=quad + '_logo')
    for fam, mid, black in entries:
        MARKER_TABLE.append((world, fam, mid, black, where))


# =============================================================================== proving ground

def stairs(m, rail_collide, x0, y, rise, run, n, landing, width, rails=(1, -1), mat='stair'):
    """n steps up along +x from x0, a landing, n steps down. Returns x at the far foot."""
    top = n * rise
    for i in range(1, n + 1):
        h = i * rise
        xa = x0 + (i - 1) * run
        m.box((xa + run / 2, y, h / 2), (run, width, h), M[mat])
    xl = x0 + n * run
    m.box((xl + landing / 2, y, top / 2), (landing, width, top), M[mat])
    xd = xl + landing
    for i in range(1, n + 1):
        h = top - (i - 1) * rise
        xa = xd + (i - 1) * run
        m.box((xa + run / 2, y, h / 2), (run, width, h), M[mat])
    x_end = xd + n * run
    for side in rails:
        yr = y + side * (width / 2 - 0.06)
        n1 = np.array([x0, yr, rise])
        nn = np.array([x0 + (n - 1) * run, yr, top])
        d1 = np.array([xd + run, yr, top])
        dn = np.array([x_end, yr, rise])
        hr = np.array([0, 0, 0.9])
        pts = [n1 + hr, nn + hr, np.array([xl + 0.3, yr, top]) + hr,
               np.array([xd - 0.3, yr, top]) + hr, d1 + hr, dn + hr]
        for a, b in zip(pts[:-1], pts[1:]):
            m.cyl_between(a, b, 0.022, M['rail'], collide=rail_collide)
        for p in (n1, nn, d1, dn):
            m.cyl_between(p, p + hr, 0.025, M['rail'], collide=rail_collide)
    return x_end


def door_wall(m, axis, fixed, a0, a1, openings, height, thick, mat, door_h=2.1, thresholds=None):
    """Wall along `axis` ('x' or 'y') at coordinate `fixed` from a0 to a1, with door openings
    [(start, end), ...]. door_h: one height for all openings, or a list (one per opening, in the
    order given). Thresholds: {index: height}."""
    heights = dict(zip(openings, door_h if isinstance(door_h, (list, tuple)) else [door_h] * len(openings)))
    cuts = sorted(openings)
    pos = a0
    segs = []
    for (o0, o1) in cuts:
        if o0 > pos:
            segs.append((pos, o0, 0, height))
        segs.append((o0, o1, heights[(o0, o1)], height))
        pos = o1
    if pos < a1:
        segs.append((pos, a1, 0, height))
    for (s0, s1, z0, z1) in segs:
        if z1 - z0 <= 1e-3 or s1 - s0 <= 1e-3:
            continue
        c = (s0 + s1) / 2
        if axis == 'x':
            m.box((c, fixed, (z0 + z1) / 2), (s1 - s0, thick, z1 - z0), mat)
        else:
            m.box((fixed, c, (z0 + z1) / 2), (thick, s1 - s0, z1 - z0), mat)
    for i, (o0, o1) in enumerate(cuts):
        th = (thresholds or {}).get(i)
        if th:
            c = (o0 + o1) / 2
            if axis == 'x':
                m.box((c, fixed, th / 2), (o1 - o0, max(thick, 0.1), th), M['wood_light'])
            else:
                m.box((fixed, c, th / 2), (max(thick, 0.1), o1 - o0, th), M['wood_light'])


def table(m, cx, cy, sx, sy, h, top_mat='wood_furn', leg_mat='trim', yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    def P(dx, dy, z):
        return (cx + c * dx - s * dy, cy + s * dx + c * dy, z)
    m.box(P(0, 0, h - 0.02), (sx, sy, 0.04), M[top_mat], rpy=(0, 0, yaw))
    for dx in (-sx / 2 + 0.05, sx / 2 - 0.05):
        for dy in (-sy / 2 + 0.05, sy / 2 - 0.05):
            m.box(P(dx, dy, (h - 0.04) / 2), (0.05, 0.05, h - 0.04), M[leg_mat], rpy=(0, 0, yaw))


def chair(m, cx, cy, yaw, seat=0.45, mat='wood_furn'):
    c, s = math.cos(yaw), math.sin(yaw)
    def P(dx, dy, z):
        return (cx + c * dx - s * dy, cy + s * dx + c * dy, z)
    m.box(P(0, 0, seat - 0.02), (0.42, 0.42, 0.04), M[mat], rpy=(0, 0, yaw), collide=False)
    for dx in (-0.18, 0.18):
        for dy in (-0.18, 0.18):
            m.box(P(dx, dy, (seat - 0.04) / 2), (0.035, 0.035, seat - 0.04), M['trim'], rpy=(0, 0, yaw),
                  collide=False)
    m.box(P(0, 0, seat / 2), (0.42, 0.42, seat), visual=False, rpy=(0, 0, yaw))   # seat + legs: one block
    m.box(P(-0.19, 0, seat + 0.22), (0.03, 0.42, 0.40), M[mat], rpy=(0, 0, yaw))


def office_chair(m, cx, cy, yaw):
    m.cyl((cx, cy, 0.03), 0.30, 0.06, M['trim'])
    m.cyl((cx, cy, 0.24), 0.03, 0.36, M['steel'])
    m.box((cx, cy, 0.46), (0.48, 0.48, 0.07), M['fabric'], rpy=(0, 0, yaw))
    c, s = math.cos(yaw), math.sin(yaw)
    m.box((cx - 0.23 * c, cy - 0.23 * s, 0.78), (0.05, 0.46, 0.55), M['fabric'], rpy=(0, 0, yaw))


class Ctx:
    """Shared state of one world while its areas are built."""

    def __init__(self, world, floors, seed):
        self.W, self.floors = world, floors
        self.models, self.dyn, self.lights, self.extra = [], [], [], []
        self.brand = Model('rover_robotics_branding')      # all logo placements of this world, visual only
        self.rnd = np.random.default_rng(seed)

    def unpack(self):
        return self.W, self.models, self.dyn, self.lights, self.floors, self.brand, self.rnd, self.extra


def lane(k):
    """y of mobility-course lane k (lanes every 3 m from y -5)."""
    return -5.0 - 3.0 * k


def pg_hub(ctx):
    """Start hub: paved areas, START sign, floor logo and the Rover Land arch."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ paved areas
    floors.add('concrete.png', 0, -41.5, 53, -2.5, 0.003, 4.0)        # mobility course
    floors.add('concrete.png', -8, -2.5, 8, 8, 0.003, 4.0)            # start hub
    floors.add('concrete.png', -2, 8, 2, 18, 0.003, 4.0)              # hub -> drone pad
    floors.add('concrete.png', -6, 18, 6, 30, 0.003, 4.0)             # drone zone
    floors.add('concrete.png', 8, 4, 47, 14, 0.003, 4.0)              # warehouse apron
    floors.add('concrete_polished.png', 12, 14, 46, 40, 0.004, 4.0)  # warehouse floor
    floors.add('concrete.png', 46, 14, 62, 42, 0.003, 4.0)            # dock yard
    floors.add('concrete.png', -44, -48, -10, 4, 0.003, 4.0)          # west plaza
    floors.add('pavers.png', -20, 16.3, -8, 17.7, 0.003, 1.2)         # apartment walk
    floors.add('pavers.png', -10, -2, -8, 17.7, 0.004, 1.2)
    zone(W, 'start', 0.0, 0.0, 0.02, 0.0, 'Hub at the origin, open concrete')
    sign(models, 'start', 'start', 3.0, -1.5, PI)
    logo.floor_logo(brand, (0.0, 3.2, 0.007), 0.0, 3.6, name='start_floor_logo')
    # Rover Land entrance arch over the hub -> drone pad path (posts and board collide; 2.9 m clear under it)
    arch = Model('rover_land_arch')
    for ax in (-3.4, 3.4):
        arch.cyl((ax, 7.6, 2.55), 0.12, 5.1, M['pole'])
    arch.box((0, 7.6, 4.0), (7.0, 0.16, 2.2), visual=False)
    logo.panel(arch, (0, 7.6, 4.0), PI / 2, (0.16, 7.0, 2.2), name='rover_land_panel')
    for sgn in (-1, 1):
        logo.wall_face(arch, (0, 7.6 + sgn * 0.0815, 4.0), sgn * PI / 2, 6.4, 2.0, 'rr_rover_land_arch.png',
                       name='rover_land_face_%d' % (sgn + 1), emissive=(0.12, 0.12, 0.12))
    models.append(arch)


def pg_mobility_a(ctx):
    """Mobility course column A (x 4-28): ramps, stairs and single steps, one lane each."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ mobility course, column A
    ma = Model('mobility_a')
    xa_spawn, xa0 = 4.0, 7.0
    for k, ang in enumerate((5, 10, 15, 20, 25, 30)):
        y = lane(k)
        h = 0.5
        run = add_slope(ma, (xa0, y, 0), 0.0, ang * DEG, h, 2.0, M['ramp'], surf=surface(0.9))
        ma.box((xa0 + run + 1.0, y, h / 2), (2.0, 2.0, h), M['ramp'], surf=surface(0.9))
        add_slope(ma, (xa0 + 2 * run + 2.0, y, 0), PI, ang * DEG, h, 2.0, M['ramp'], surf=surface(0.9))
        name = 'ramp_%02d' % ang
        zone(W, name, xa_spawn, y, 0.02, 0.0,
             '%d deg ramp, 0.5 m rise (run %.2f m), 2 m platform, same slope down' % (ang, run))
        sign(models, name, name, xa0 - 0.6, y + 1.25, PI)
    y = lane(6)
    stairs(ma, True, xa0, y, 0.17, 0.28, 7, 1.5, 1.4)
    zone(W, 'stairs_indoor', xa_spawn, y, 0.02, 0.0,
         'Indoor stairs 17 cm rise / 28 cm run, 7 up, 1.5 m landing (1.19 m), 7 down, handrails both sides')
    sign(models, 'stairs_indoor', 'stairs_indoor', xa0 - 0.6, y + 1.25, PI)
    y = lane(7)
    stairs(ma, True, xa0, y, 0.20, 0.22, 5, 1.2, 1.2, rails=(1,))
    zone(W, 'stairs_steep', xa_spawn, y, 0.02, 0.0,
         'Steep stairs 20 cm rise / 22 cm run (42 deg), 5 up, 1.2 m landing, 5 down, rail on the left')
    sign(models, 'stairs_steep', 'stairs_steep', xa0 - 0.6, y + 1.25, PI)
    for i, hs in enumerate((0.05, 0.10, 0.15, 0.20)):
        y = lane(8 + i)
        ma.box((xa0 + 1.25, y, hs / 2), (2.5, 2.0, hs), M['step'])
        name = 'step_%02d' % int(round(hs * 100))
        zone(W, name, xa_spawn, y, 0.02, 0.0, 'Single step %d cm, 2.5 m deep, then the same step down' %
             int(round(hs * 100)))
        sign(models, name, name, xa0 - 0.6, y + 1.25, PI)
    models.append(ma)


def pg_mobility_b(ctx):
    """Mobility course column B (x 33-52): curbs, gaps, rubble, gravel, side slopes, corridor, floors, thresholds."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ mobility course, column B
    mb = Model('mobility_b')
    xb_spawn, xb0 = 33.0, 36.0
    # curbs
    y = lane(0)
    mb.box((xb0 + 1.25, y, 0.05), (2.5, 2.4, 0.10), M['curb'])
    mb.box((xb0 + 5.75, y, 0.075), (2.5, 2.4, 0.15), M['curb'])
    zone(W, 'curb', xb_spawn, y, 0.02, 0.0, 'Curb 10 cm up/down (2.5 m), then curb 15 cm up/down')
    sign(models, 'curb', 'curb', xb0 - 0.6, y + 1.35, PI)
    # gaps
    y = lane(1)
    hdeck = 0.3
    run = add_slope(mb, (xb0, y, 0), 0.0, 10 * DEG, hdeck, 1.6, M['deck'])
    xs = xb0 + run
    for gap in (0.10, 0.20, 0.30, None):
        mb.box((xs + 0.75, y, hdeck / 2), (1.5, 1.6, hdeck), M['deck'])
        xs += 1.5 + (gap or 0)
    add_slope(mb, (xs + run, y, 0), PI, 10 * DEG, hdeck, 1.6, M['deck'])
    zone(W, 'gaps', xb_spawn, y, 0.02, 0.0,
         '0.3 m deck (10 deg ramps) with gaps 10, 20, 30 cm across the lane, 0.3 m deep')
    sign(models, 'gaps', 'gaps', xb0 - 0.6, y + 1.35, PI)
    # rubble
    y = lane(2)
    rub = Batch('pg', 'rubble')
    (s0, s1), (h0, h1) = spec.RUBBLE_SIZE, spec.RUBBLE_BOX_H
    for _ in range(spec.RUBBLE_N):
        sx, sy, sz = rnd.uniform(s0, s1), rnd.uniform(s0, s1), rnd.uniform(h0, h1)
        cx, cy = rnd.uniform(xb0 + 0.3, xb0 + 7.7), y + rnd.uniform(-1.15, 1.15)
        rpy = (rnd.uniform(-0.3, 0.3), rnd.uniform(-0.3, 0.3), rnd.uniform(-PI, PI))
        c = (cx, cy, sz * spec.RUBBLE_SINK)
        rub.get('rock').box(c, (sx, sy, sz), rpy)
    rub.attach(mb, collide=True)
    zone(W, 'rubble', xb_spawn, y, 0.02, 0.0, spec.rubble_text() + ' over 8 x 2.3 m')
    sign(models, 'rubble', 'rubble', xb0 - 0.6, y + 1.35, PI)
    # gravel
    y = lane(3)
    grv = Batch('pg', 'gravel')
    gx = np.arange(xb0 + 0.1, xb0 + 8.0, 0.26)
    gy = np.arange(y - 1.15, y + 1.15, 0.26)
    for px in gx:
        for py in gy:
            r = rnd.uniform(*spec.GRAVEL_R)
            c = (px + rnd.uniform(-0.06, 0.06), py + rnd.uniform(-0.06, 0.06), -spec.GRAVEL_SINK * r)
            grv.get('gravel').sphere(c, r, seg=6, rings=4)
    grv.attach(mb, collide=True)
    floors.add('dirt.png', xb0, y - 1.2, xb0 + 8, y + 1.2, 0.006, 2.0)
    zone(W, 'gravel', xb_spawn, y, 0.02, 0.0, spec.gravel_text() + ', 0.26 m grid, 8 m long')
    sign(models, 'gravel', 'gravel', xb0 - 0.6, y + 1.35, PI)
    # side slopes: solid wedges (spawn on the slope); 0.35 m end walls at x 36 and 44 keep a robot driving
    # along the slope from falling off its ends; the high edge is a vertical face to the next lane.
    # The 20 deg slope sits in lane 11 with empty lanes 5, 10 and 12 around the slopes, so a robot can
    # drive on and off either slope from its low side and nothing butts against the high edges.
    for k, ang in ((4, 10), (11, 20)):
        y = lane(k)
        rise = 3.0 * math.tan(ang * DEG)
        start = (xb0 + 4.0, y - 1.5, 0)
        add_slope(mb, start, PI / 2, ang * DEG, rise, 8.0, M['ramp'], surf=surface(0.9))
        for side in (1, -1):
            slope_curb(mb, start, PI / 2, ang * DEG, rise, 8.0, side, 0.35, M['curb'])
        name = 'side_slope_%02d' % ang
        zone(W, name, xb0 + 1.0, y, 1.5 * math.tan(ang * DEG) + 0.08, 0.0,
             '%d deg cross slope, 7.7 m between 0.35 m end walls, 3 m wide; spawns on the slope heading +x; '
             'high edge drops %.2f m to the next lane' % (ang, rise))
        sign(models, name, name, xb0 - 0.6, y + 1.35, PI)
    # narrow corridor
    y = lane(6)
    for (x0, x1, w) in ((0, 3, 1.0), (3, 6, 0.75), (6, 9, 0.6)):
        for sgn in (1, -1):
            mb.box((xb0 + (x0 + x1) / 2, y + sgn * (w / 2 + 0.05), 0.4), (x1 - x0, 0.1, 0.8), M['wall'])
    zone(W, 'corridor', xb_spawn, y, 0.02, 0.0, 'Corridor 1.0 m, 0.75 m, 0.6 m clear width, 3 m each, walls 0.8 m')
    sign(models, 'corridor', 'corridor', xb0 - 0.6, y + 1.35, PI)
    # low-friction and wet patches (box top 1 mm above the ground plane)
    for k, name, mu, mat in ((7, 'ice', 0.05, 'ice'), (8, 'wet', spec.WET_MU, 'wet')):
        y = lane(k)
        tex = 'ice.png' if name == 'ice' else 'wet_concrete.png'
        mb.box((xb0 + 3.0, y, -0.0245), (6.0, 2.4, 0.051), M[mat], surf=surface(mu), visual=False)
        floors.add(tex, xb0, y - 1.2, xb0 + 6.0, y + 1.2, 0.006, 2.0)
        if name == 'wet':
            # wet ramp after the flat patch: same friction on a slope, where it matters
            xw, ang, h = xb0 + 6.5, spec.WET_RAMP_DEG * DEG, 0.5
            run = add_slope(mb, (xw, y, 0), 0.0, ang, h, 2.4, M['wet'], surf=surface(mu))
            mb.box((xw + run + 1.0, y, h / 2), (2.0, 2.4, h), M['wet'], surf=surface(mu))
            add_slope(mb, (xw + 2 * run + 2.0, y, 0), PI, ang, h, 2.4, M['wet'], surf=surface(mu))
            desc = ('Wet-look patch, mu %.2f, 6 x 2.4 m, then a %d deg wet ramp (same mu, 0.5 m rise, 2 m platform)'
                    % (mu, spec.WET_RAMP_DEG))
        else:
            desc = 'Low-friction (ice) patch, mu %.2f, 6 x 2.4 m' % mu
        zone(W, name, xb_spawn, y, 0.02, 0.0, desc)
        sign(models, name, name, xb0 - 0.6, y + 1.35, PI)
    # high-friction rubber mat in lane 10, between the thresholds and the 20 deg side slope (flat, 1 mm proud)
    y = lane(10)
    mb.box((xb0 + 4.0, y, -0.0245), (8.0, 2.4, 0.051), M['rubber'], surf=surface(spec.GRIP_MU), visual=False)
    floors.add('rubber_mat.png', xb0, y - 1.2, xb0 + 8.0, y + 1.2, 0.006, 2.0)
    zone(W, 'high_friction', xb_spawn, y, 0.02, 0.0,
         'High-friction rubber mat, mu %.1f, 8 x 2.4 m (concrete 1.2): spin-in-place / skid-steer turning load, '
         'braking' % spec.GRIP_MU)
    sign(models, 'high_friction', 'high_friction', xb0 - 0.6, y + 1.35, PI)
    # door thresholds
    y = lane(9)
    for i, th in enumerate((0.01, 0.02, 0.03, 0.02)):
        x = xb0 + 1.0 + 3.0 * i
        door_wall(mb, 'y', x, y - 1.45, y + 1.45, [(y - 0.45, y + 0.45)], 2.4, 0.12, M['wall'],
                  thresholds={0: th})
        if i == 3:   # bevelled 1:2 on both sides (the others are square-edged test fixtures)
            for sgn in (1, -1):
                add_slope(mb, (x - sgn * (0.06 + 2 * th), y, 0), 0.0 if sgn > 0 else PI, math.atan(0.5), th, 0.9,
                          M['wood_light'], thick=0.03)
    zone(W, 'thresholds', xb_spawn, y, 0.02, 0.0,
         'Four 0.9 m doorways: square-edged 1, 2, 3 cm thresholds, then a 2 cm threshold bevelled 1:2')
    sign(models, 'thresholds', 'thresholds', xb0 - 0.6, y + 1.55, PI)
    models.append(mb)
    # lane lines
    for xa, xb in ((1, 30), (31, 52)):
        for k in range(13):
            floors.add('yellow', xa, lane(k) + 1.47, xb, lane(k) + 1.53, 0.008)


def pg_warehouse(ctx):
    """Warehouse (x 12-46, y 14-40): racks, pallets, workbench; the loading dock east of it."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ warehouse
    wh = Model('warehouse')
    bt = Batch('pg', 'warehouse')
    # south wall: 4 m roller door (4.5 m high) and a 1 m pedestrian door (2.1 m); east wall: 2.5 m door
    # (3 m high) to the dock yard next to the foot of the loading-dock ramp
    door_wall(wh, 'x', 14.0, 12.0, 46.0, [(18.0, 22.0), (39.5, 40.5)], 6.0, 0.2, M['wall_whs'],
              door_h=[4.5, 2.1])
    wh.box((29.0, 40.0, 3.0), (34.2, 0.2, 6.0), M['wall_whs'])
    wh.box((12.0, 27.0, 3.0), (0.2, 26.0, 6.0), M['wall_whs'])
    door_wall(wh, 'y', 46.0, 14.0, 40.0, [(37.0, 39.5)], 6.0, 0.2, M['wall_whs'], door_h=3.0)
    # no roof: open from above for top-down camera views (the point lights stay at 5.5 m)
    sign(models, 'warehouse', 'warehouse', 23.0, 13.6, -PI / 2, height=2.0, w=1.2, h=0.6)
    logo.panel(brand, (31.0, 13.87, 4.6), -PI / 2, (0.05, 5.6, 2.2), name='warehouse_logo_panel')
    logo.wall_logo(brand, (31.0, 13.843, 4.6), -PI / 2, 4.8, 'horizontal_white', name='warehouse_logo')
    rack_rows = (21.0, 27.0, 33.0)
    xr0, bay, nb = 16.0, 2.7, 4
    for row, cy in enumerate(rack_rows):
        for side in (-1, 1):
            y0 = cy + side * 0.1
            y1 = cy + side * 1.1
            yc = (y0 + y1) / 2
            for b in range(nb + 1):
                x = xr0 + b * bay
                for yy in (y0, y1):
                    if yy == y1:   # aisle-side posts collide; flue-side posts are visual only
                        wh.box((x, yy, 2.25), (0.08, 0.08, 4.5), visual=False)
                    bt.get('rack_blue').box((x, yy, 2.25), (0.08, 0.08, 4.5))
            for lvl in (1.5, 3.0):
                for yy in (y0, y1):
                    c = (xr0 + nb * bay / 2, yy, lvl - 0.06)
                    bt.get('rack_orange').box(c, (nb * bay, 0.05, 0.12))
                c = (xr0 + nb * bay / 2, yc, lvl)
                bt.get('steel').box(c, (nb * bay, 1.0, 0.02))
            for b in range(nb):
                for lvl in (0.0, 1.51, 3.01):
                    top = 0.0
                    for slot in (0, 1):
                        if rnd.random() < 0.25:
                            continue
                        px = xr0 + b * bay + 0.1 + 0.6 + slot * 1.3
                        hload = rnd.uniform(0.5, 1.0) if lvl < 3 else rnd.uniform(0.4, 0.8)
                        pc = (px, yc, lvl + 0.072)
                        bt.get('pallet').box(pc, (1.2, 1.0, 0.144))
                        lc = (px, yc, lvl + 0.144 + hload / 2)
                        bt.get('cardboard').box(lc, (1.1, 0.9, hload))
                        if lvl == 0.0:
                            wh.box((px, yc, lvl + (0.144 + hload) / 2), (1.2, 1.0, 0.144 + hload),
                                   visual=False)
                        top = max(top, 0.144 + hload)
                    if lvl > 0.0:
                        # upper levels: one collision box per bay from the beam underside (lvl - 0.12) to the
                        # top of its tallest load (beams, deck and loads in one shape; fewer static shapes)
                        z0, z1 = lvl - 0.13, lvl + top
                        wh.box((xr0 + b * bay + bay / 2, yc, (z0 + z1) / 2), (bay, 1.05, z1 - z0), visual=False)
        mid = (30, 31, 32)[row]
        wall_marker(wh, W, 'aruco_4x4_50', mid, 0.20, (xr0 - 0.06, cy, 1.0), PI,
                    'Warehouse rack row %d, west end, centre 1.0 m' % (row + 1))
    # floor pallets near the door
    for i in range(6):
        px, py = 30.5 + (i % 3) * 1.6, 17.0 + (i // 3) * 1.6
        hload = rnd.uniform(0.4, 1.2)
        bt.get('pallet').box((px, py, 0.072), (1.2, 1.0, 0.144))
        bt.get('cardboard').box((px, py, 0.144 + hload / 2), (1.1, 0.9, hload))
        wh.box((px, py, (0.144 + hload) / 2), (1.2, 1.0, 0.144 + hload), visual=False)
    # aisle lines
    for cy in (24.0, 30.0):
        for sgn in (-1, 1):
            floors.add('yellow', 15.0, cy + sgn * 1.6 - 0.04, 28.0, cy + sgn * 1.6 + 0.04, 0.008)
    # workbench
    table(wh, 39.0, 30.0, 2.0, 0.8, 0.9, top_mat='wood_light', leg_mat='steel')
    wh.box((39.0, 30.38, 1.15), (2.0, 0.04, 0.5), M['wood_light'])       # back board
    floor_marker(wh, W, 'aruco_4x4_50_id21.png', None, (38.15, 29.75, 0.9015), 0.1333,
                 'Workbench top, front-left corner (fixed reference)', [('aruco_4x4_50', 21, 0.10)])
    tray = Model('tray', (39.5, 29.95, 0.905), static=False)
    tray.box((0, 0, 0.005), (0.30, 0.22, 0.01), M['blue'], surf=surface(0.9))
    for sx, sy, px, py in ((0.30, 0.01, 0, 0.105), (0.30, 0.01, 0, -0.105), (0.01, 0.22, 0.145, 0),
                           (0.01, 0.22, -0.145, 0)):
        tray.box((px, py, 0.025), (sx, sy, 0.04), M['blue'])
    floor_quad_visual(tray, QZ, textured('aruco_4x4_50_id20.png', 0.7, uri=MARKER_URI),
                      (0, 0, 0.0105), 0.1067, 0.1067)
    logo.floor_logo(tray, (0.099, 0, 0.0109), 0.0, 0.08, 'horizontal', name='tray_logo')
    MARKER_TABLE.append((W, 'aruco_4x4_50', 20, 0.08, 'Workbench tray floor (tray is dynamic, 0.3 kg)'))
    tray.set_inertial(0.3, 0.0013, 0.0023, 0.0035)
    dyn.append(tray)
    cols = ('red', 'green', 'blue', 'yellow')
    for i, cname in enumerate(cols):
        dyn.append(dyn_box('block_%s' % cname, (38.3 + 0.12 * i, 29.8, 0.9 + 0.026), (0.05, 0.05, 0.05),
                           0.1, M[cname]))
    dyn.append(dyn_cyl('cylinder_a', (39.0, 30.1, 0.9 + 0.061), 0.03, 0.12, 0.15, M['orange']))
    dyn.append(dyn_cyl('cylinder_b', (39.15, 30.1, 0.9 + 0.061), 0.03, 0.12, 0.15, M['green']))
    # parts bin on the floor
    for sx, sy, px, py in ((0.4, 0.01, 0, 0.15), (0.4, 0.01, 0, -0.15), (0.01, 0.3, 0.2, 0), (0.01, 0.3, -0.2, 0)):
        wh.box((40.6 + px, 29.2 + py, 0.15), (sx, sy, 0.3), M['blue'])
    zone(W, 'warehouse_entrance', 20.0, 11.0, 0.02, PI / 2, 'Outside the 4 m roller door, facing in (+y)')
    zone(W, 'warehouse_aisle', 14.0, 24.0, 0.02, 0.0, 'West end of the aisle between rack rows 1 and 2, facing +x')
    zone(W, 'warehouse_workbench', 39.0, 28.6, 0.02, PI / 2,
         'Facing the 0.9 m workbench (blocks, cylinders, ArUco tray) 1 m ahead')
    for i, (lx, ly) in enumerate(((20, 18), (20, 30), (34, 18), (34, 34))):
        lights.append(point_light('warehouse_light_%d' % i, (lx, ly, 5.5), 16.0, 0.8))

    # loading dock (east of the warehouse)
    dk = Model('loading_dock')
    hd = 1.2
    dk.box((49.1, 24.0, hd / 2), (5.8, 12.0, hd), M['concrete_dark'])
    run = add_slope(dk, (50.0, 30.0 + hd / math.tan(10 * DEG), 0), -PI / 2, 10 * DEG, hd, 3.0, M['concrete'],
                    surf=surface(0.9))
    for yb in (18.6, 21.4):
        dk.box((52.05, yb, hd - 0.2), (0.1, 0.25, 0.3), M['rubber'])
    floor_quad_visual(dk, QZ, textured('hazard.png', 0.8), (51.85, 24.0, hd + 0.002), 0.3, 12.0)
    trailer = Model('trailer', (56.5, 20.0, 0))
    trailer.box((0, 0, 2.5), (8.0, 2.5, 2.6), M['white'])
    trailer.box((0, 0, 1.12), (8.0, 2.4, 0.16), M['trim'])
    for wx in (-2.2, -3.2):
        for wy in (-1.0, 1.0):
            trailer.cyl((wx, wy, 0.5), 0.5, 0.3, M['tyre'], rpy=(PI / 2, 0, 0))
    for wy in (-0.9, 0.9):
        trailer.box((2.8, wy, 0.52), (0.12, 0.12, 1.04), M['trim'])
    models += [dk, trailer]
    sign(models, 'loading_dock', 'loading_dock', 47.0, 36.5, -PI / 2)
    zone(W, 'loading_dock_ramp', 50.0, 38.5, 0.02, -PI / 2, 'Foot of the 10 deg ramp up to the 1.2 m dock')
    zone(W, 'loading_dock_edge', 49.5, 27.0, hd + 0.03, 0.0,
         'On the 1.2 m dock, 2.5 m from the open edge (cliff), facing +x; trailer at y 18.8-21.2')

    bt.attach(wh)
    models.append(wh)


def pg_apartment(ctx):
    """Apartment (x -34..-20, y 12..22): kitchen, living room, office, bedroom, hallway."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ apartment
    ap = Model('apartment')
    ab = Batch('pg', 'apartment')
    X0, X1, Y0, Y1 = -34.0, -20.0, 12.0, 22.0
    H = 2.6
    floors.add('tile.png', -34, 12, -27, 16.4, 0.005, 1.2)
    floors.add('wood.png', -27, 12, -20, 16.4, 0.005, 1.6)
    floors.add('wood.png', -34, 16.4, -20, 17.6, 0.005, 1.6)
    floors.add('wood.png', -34, 17.6, -24, 22, 0.005, 1.6)
    floors.add('carpet.png', -24, 17.6, -20, 22, 0.005, 1.0)
    door_wall(ap, 'x', Y0, X0 - 0.1, X1 + 0.1, [], H, 0.2, M['wall_ext'])
    door_wall(ap, 'x', Y1, X0 - 0.1, X1 + 0.1, [], H, 0.2, M['wall_ext'])
    door_wall(ap, 'y', X0, Y0, Y1, [], H, 0.2, M['wall_ext'])
    door_wall(ap, 'y', X1, Y0, Y1, [(16.5, 17.5)], H, 0.2, M['wall_ext'], thresholds={0: 0.02})
    # no roof: open from above for top-down camera views
    door_wall(ap, 'x', 16.4, X0, X1, [(-30.4, -28.8), (-23.5, -22.6)], H, 0.1, M['wall'])
    # living-room door at the west end of the hall, clear of the TV unit (x -30.8..-29.2) and the armchair
    door_wall(ap, 'x', 17.6, X0, X1, [(-33.6, -31.8), (-22.5, -21.6)], H, 0.1, M['wall'])
    door_wall(ap, 'y', -27.0, Y0, 16.4, [], H, 0.1, M['wall'])
    door_wall(ap, 'y', -24.0, 17.6, Y1, [], H, 0.1, M['wall'])
    # kitchen
    ap.box((-31.2, 12.4, 0.43), (5.4, 0.6, 0.86), M['cabinet'])
    ap.box((-31.2, 12.42, 0.88), (5.42, 0.64, 0.04), M['counter_top'])
    ap.box((-33.6, 13.65, 0.43), (0.6, 1.9, 0.86), M['cabinet'])
    ap.box((-33.58, 13.65, 0.88), (0.64, 1.9, 0.04), M['counter_top'])
    ap.box((-31.2, 12.28, 1.8), (5.4, 0.35, 0.7), M['cabinet'])
    ap.box((-33.55, 15.35, 0.9), (0.7, 0.7, 1.8), M['steel'])
    ab.get('steel').box((-31.0, 12.45, 0.9015), (0.6, 0.4, 0.003))
    ab.get('screen').box((-29.4, 12.42, 0.9015), (0.6, 0.5, 0.003))
    table(ap, -30.5, 14.8, 1.2, 0.8, 0.75)
    for (dx, dy, yaw) in ((-0.75, 0, 0), (0.75, 0, PI), (0, -0.55, PI / 2), (0, 0.55, -PI / 2)):
        chair(ap, -30.5 + dx, 14.8 + dy, yaw)
    ctop = 0.90
    items = [('cup_1', 'cyl', (-32.8, 12.45), (0.04, 0.10), 0.25, 'white'),
             ('can_1', 'cyl', (-32.2, 12.5), (0.033, 0.122), 0.37, 'red'),
             ('can_2', 'cyl', (-32.05, 12.45), (0.033, 0.122), 0.37, 'green'),
             ('cereal_box', 'box', (-30.3, 12.3), (0.19, 0.07, 0.28), 0.45, 'orange'),
             ('bottle', 'cyl', (-28.9, 12.45), (0.035, 0.25), 0.6, 'bottle'),
             ('cup_3', 'cyl', (-33.55, 13.5), (0.04, 0.10), 0.25, 'red')]
    for name, kind, (x, y), dims, mass, mat in items:
        if kind == 'cyl':
            dyn.append(dyn_cyl(name, (x, y, ctop + dims[1] / 2 + 0.001), dims[0], dims[1], mass, M[mat]))
        else:
            dyn.append(dyn_box(name, (x, y, ctop + dims[2] / 2 + 0.001), dims, mass, M[mat]))
    dyn.append(dyn_cyl('table_cup', (-30.7, 14.7, 0.75 + 0.051), 0.04, 0.10, 0.25, M['green']))
    # living room
    ap.box((-30.0, 21.45, 0.21), (2.0, 0.9, 0.42), M['fabric'])
    ap.box((-30.0, 21.8, 0.62), (2.0, 0.2, 0.45), M['fabric'])
    for sx in (-1, 1):
        ap.box((-30.0 + sx * 0.95, 21.45, 0.30), (0.12, 0.9, 0.6), M['fabric'])
    ap.box((-33.1, 19.6, 0.21), (0.8, 0.8, 0.42), M['fabric2'])
    ap.box((-33.45, 19.6, 0.6), (0.12, 0.8, 0.4), M['fabric2'])
    table(ap, -30.0, 20.2, 1.0, 0.5, 0.45, top_mat='wood_light')
    dyn.append(dyn_box('book', (-30.2, 20.2, 0.45 + 0.016), (0.24, 0.17, 0.03), 0.5, M['blue']))
    ap.box((-30.0, 20.0, 0.006), (2.4, 1.8, 0.012), visual=False, surf=surface(1.0))
    floors.add('carpet.png', -31.2, 19.1, -28.8, 20.9, 0.0125, 1.2)
    ap.box((-30.0, 17.9, 0.25), (1.6, 0.4, 0.5), M['wood_furn'])
    ap.box((-30.0, 17.9, 0.85), (1.2, 0.05, 0.7), M['screen'])
    ap.cyl_between((-27.8, 18.0, 0.006), (-27.8, 21.0, 0.006), 0.006, M['black'])
    ap.cyl_between((-28.3, 18.0, 0.012), (-28.2, 21.0, 0.012), 0.012, M['black'])
    ap.box((-26.0, 19.8, 0.0125), (0.08, 4.0, 0.025), M['yellow'])
    ap.cyl((-25.0, 21.5, 0.15), 0.18, 0.3, M['cardboard'])
    ap.sph((-25.0, 21.5, 0.6), 0.3, M['leaf'])
    ap.cyl((-33.4, 21.5, 0.8), 0.015, 1.6, M['steel'])
    ap.cyl((-33.4, 21.5, 1.65), 0.15, 0.25, M['white'], collide=False)
    # office
    table(ap, -25.5, 12.45, 1.4, 0.7, 0.75)
    table(ap, -20.45, 14.2, 0.7, 1.4, 0.75)
    office_chair(ap, -25.5, 13.35, PI / 2 + PI)
    office_chair(ap, -21.3, 14.2, 0.0)
    ap.box((-25.5, 12.25, 1.0), (0.55, 0.04, 0.35), M['screen'])
    ap.box((-25.5, 12.3, 0.8), (0.2, 0.15, 0.06), M['trim'])
    ap.box((-25.5, 12.6, 0.75 + 0.01), (0.44, 0.14, 0.02), M['trim'])
    dyn.append(dyn_cyl('office_mug', (-25.0, 12.6, 0.75 + 0.051), 0.04, 0.10, 0.25, M['red']))
    sx0 = -26.77
    ap.box((sx0 - 0.165, 14.5, 0.9), (0.02, 0.9, 1.8), M['wood_light'])
    for sy in (-0.44, 0.44):
        ap.box((sx0, 14.5 + sy, 0.9), (0.35, 0.02, 1.8), M['wood_light'])
    for lvl in (0.02, 0.40, 0.78, 1.16, 1.54, 1.79):
        ap.box((sx0, 14.5, lvl), (0.35, 0.9, 0.02), M['wood_light'])
    for i, lvl in enumerate((0.40, 0.78, 1.16)):
        for j in range(5):
            ab.get(('red', 'blue', 'green', 'orange', 'white')[(i + j) % 5]).box(
                (sx0 + 0.02, 14.15 + j * 0.035, lvl + 0.01 + 0.12), (0.22, 0.03, 0.24))
        ap.box((sx0 + 0.02, 14.15 + 0.07, lvl + 0.13), (0.22, 0.175, 0.24), visual=False)
    dyn.append(dyn_box('shelf_box_1', (sx0, 14.65, 0.79 + 0.061), (0.15, 0.15, 0.12), 0.3, M['cardboard']))
    dyn.append(dyn_cyl('shelf_can', (sx0, 14.85, 0.41 + 0.061), 0.033, 0.122, 0.37, M['yellow']))
    # bedroom
    ap.box((-21.0, 20.9, 0.25), (1.4, 2.0, 0.5), M['fabric2'])
    ap.box((-21.0, 21.85, 0.55), (1.4, 0.08, 1.1), M['wood_furn'])
    ap.box((-22.2, 21.6, 0.28), (0.45, 0.4, 0.55), M['wood_furn'])
    # ArUco (4x4_50) room markers, 15 cm, centre 1.0 m, on a wall face of each room, readable into the room
    for mid, pos, yaw, where in (
            (40, (-32.2, 16.348, 1.0), -PI / 2, 'Apartment kitchen, hall wall (south face), centre 1.0 m'),
            (41, (-27.0, 17.652, 1.0), PI / 2, 'Apartment living room, hall wall (north face), centre 1.0 m'),
            (42, (-26.948, 13.2, 1.0), 0.0, 'Apartment office, west wall left of the bookshelf, centre 1.0 m'),
            (43, (-23.948, 19.3, 1.0), 0.0, 'Apartment bedroom, west wall, centre 1.0 m'),
            (44, (-33.898, 17.0, 1.0), 0.0, 'Apartment hallway, west end wall, centre 1.0 m')):
        wall_marker(ap, W, 'aruco_4x4_50', mid, 0.15, pos, yaw, where)
    # manipulation: fixed reference on the dining table, a dynamic ArUco tray on it, an ArUco cube on the counter
    floor_marker(ap, W, 'aruco_4x4_50_id45.png', None, (-31.02, 14.48, 0.7515), 0.1333,
                 'Apartment dining table top, west-south corner (fixed reference)', [('aruco_4x4_50', 45, 0.10)],
                 logo_at='east')
    atray = Model('apartment_tray', (-30.1, 14.95, 0.755), static=False)
    atray.box((0, 0, 0.005), (0.30, 0.22, 0.01), M['blue'], surf=surface(0.9))
    for sx, sy, px, py in ((0.30, 0.01, 0, 0.105), (0.30, 0.01, 0, -0.105), (0.01, 0.22, 0.145, 0),
                           (0.01, 0.22, -0.145, 0)):
        atray.box((px, py, 0.025), (sx, sy, 0.04), M['blue'])
    floor_quad_visual(atray, QZ, textured('aruco_4x4_50_id46.png', 0.7, uri=MARKER_URI),
                      (0, 0, 0.0105), 0.1067, 0.1067)
    logo.floor_logo(atray, (0.099, 0, 0.0109), 0.0, 0.08, 'horizontal', name='atray_logo')
    MARKER_TABLE.append((W, 'aruco_4x4_50', 46, 0.08, 'Apartment dining-table tray floor (tray is dynamic, 0.3 kg)'))
    atray.set_inertial(0.3, 0.0013, 0.0023, 0.0035)
    dyn.append(atray)
    cube = Model('apartment_aruco_cube', (-31.65, 12.5, 0.90 + 0.0351), static=False)
    cube.box((0, 0, 0), (0.07, 0.07, 0.07), M['white'], surf=surface(0.9))
    floor_quad_visual(cube, QZ, textured('aruco_4x4_50_id47.png', 0.7, uri=MARKER_URI),
                      (0, 0, 0.0352), 0.0667, 0.0667)
    for k, (lx, ly, lyaw) in enumerate(((0.0352, 0, 0.0), (-0.0352, 0, PI), (0, 0.0352, PI / 2), (0, -0.0352, -PI / 2))):
        logo.wall_logo(cube, (lx, ly, 0.0), lyaw, 0.06, 'horizontal', name='cube_logo_%d' % k)
    MARKER_TABLE.append((W, 'aruco_4x4_50', 47, 0.05, 'Apartment kitchen counter, top of a 7 cm cube (dynamic, 0.15 kg)'))
    cube.set_inertial(0.15, *box_inertia(0.15, 0.07, 0.07, 0.07))
    dyn.append(cube)
    ab.attach(ap)
    models.append(ap)
    for i, (lx, ly) in enumerate(((-30.5, 14.2), (-23.5, 14.2), (-27.0, 17.0), (-29.0, 19.8), (-22.0, 19.8))):
        lights.append(point_light('apartment_light_%d' % i, (lx, ly, 2.45), 7.0, 0.6))
    sign(models, 'apartment', 'apartment', -18.5, 18.3, 0.0)
    zone(W, 'apartment_entrance', -16.5, 17.0, 0.02, PI,
         'Outside the 1.0 m front door (2 cm threshold), facing in (-x)')
    zone(W, 'apartment_hall', -21.0, 17.0, 0.02, PI,
         'Inside the 1.2 m hallway, facing -x; living-room door (1.8 m) on the right at its west end, x -33.6..-31.8')
    zone(W, 'apartment_kitchen', -29.6, 15.7, 0.02, -PI / 2,
         'Kitchen, facing the 0.9 m counter (cups, cans, boxes) and the 0.75 m table')
    zone(W, 'apartment_living', -26.8, 19.5, 0.02, PI,
         'Living room, facing -x: cables r 6 mm (1.0 m ahead) and r 12 mm (1.5 m), rug edge (12 mm) at 2.0 m; '
         '2.5 cm cable cover 0.8 m behind')
    zone(W, 'apartment_office', -23.6, 14.3, 0.02, PI,
         'Office, facing the bookshelf on the west wall (shelves 0.40/0.78/1.16/1.54 m); desk to the left')


def pg_humanoid(ctx):
    """Humanoid area (x -40..-14, y -25..-7): walkway loop, stairs, 1:12 ramp, doors, tables."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ humanoid walkways
    hu = Model('humanoid_area')
    floors.add('pavers.png', -40, -8.75, -14, -7.25, 0.006, 1.2)
    floors.add('pavers.png', -40, -24.75, -14, -23.25, 0.006, 1.2)
    floors.add('pavers.png', -40.75, -24.75, -39.25, -7.25, 0.006, 1.2)
    floors.add('pavers.png', -14.75, -24.75, -13.25, -7.25, 0.006, 1.2)
    stairs(hu, True, -34.0, -12.0, 0.17, 0.28, 8, 1.5, 1.2)
    zone(W, 'humanoid_stairs', -36.5, -12.0, 0.02, 0.0,
         'Stairs 17/28 cm, 8 up (1.36 m), landing, 8 down, handrails both sides at 0.9 m')
    rise = 0.5
    run = add_slope(hu, (-36.0, -16.0, 0), 0.0, math.atan(1 / 12.0), rise, 1.5, M['concrete'])
    hu.box((-36.0 + run + 0.75, -16.0, rise / 2), (1.5, 1.5, rise), M['concrete'])
    add_slope(hu, (-36.0 + 2 * run + 1.5, -16.0, 0), PI, math.atan(1 / 12.0), rise, 1.5, M['concrete'])
    for sgn in (1, -1):
        yr = -16.0 + sgn * 0.70
        pts = [(-36.0, yr, 0.9), (-36.0 + run, yr, 0.9 + rise), (-36.0 + run + 1.5, yr, 0.9 + rise),
               (-36.0 + 2 * run + 1.5, yr, 0.9)]
        for a, b in zip(pts[:-1], pts[1:]):
            hu.cyl_between(a, b, 0.022, M['rail'])
        for p in pts:
            hu.cyl_between((p[0], p[1], p[2] - 0.9), p, 0.025, M['rail'])
    zone(W, 'humanoid_ramp', -38.0, -16.0, 0.02, 0.0, '1:12 accessible ramp, 0.5 m rise, landing, handrails')
    door_wall(hu, 'x', -20.0, -38.0, -26.0, [(-36.45, -35.55), (-33.5, -32.5), (-30.4, -28.6)], 2.4, 0.15,
              M['wall'])
    zone(W, 'humanoid_doors', -33.0, -18.0, 0.02, -PI / 2,
         'Facing a wall with 0.9 m, 1.0 m and 1.8 m door openings (2.1 m high)')
    for i, (hh, nm) in enumerate(((0.45, 'coffee'), (0.73, 'desk'), (0.75, 'dining'), (0.90, 'counter'),
                                  (1.05, 'bar'))):
        table(hu, -24.0 + 2.0 * i, -21.5, 1.2, 0.7, hh, top_mat='wood_light')
    hu.box((-24.0, -19.8, 0.225), (1.4, 0.4, 0.45), M['bench_wood'])
    zone(W, 'humanoid_tables', -20.0, -18.5, 0.02, -PI / 2,
         'Facing tables at 0.45, 0.73, 0.75, 0.90, 1.05 m (x -24..-16) and a 0.45 m bench')
    zone(W, 'humanoid_walkway', -38.0, -8.0, 0.02, 0.0, 'Flat 1.5 m paved loop around the area, 26 x 17 m')
    sign(models, 'humanoid', 'humanoid', -40.0, -6.0, 0.0)
    models.append(hu)


def pg_docking(ctx):
    """Docking stations (x -38..-16, y -44) with ArUco / AprilTag markers."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ docking stations
    dz = Model('docking')
    dz.box((-27.0, -44.1, 0.75), (22.0, 0.2, 1.5), M['wall_ext'])
    docks = ((1, -33.0, 0.60, 0.25, 0.50, 10, 0.15, 0.32, 0, 0.10, 0.75),
             (2, -27.0, 0.60, 0.25, 0.50, 11, 0.15, 0.32, 1, 0.10, 0.75),
             (3, -21.0, 0.80, 0.30, 0.90, 12, 0.20, 0.55, 2, 0.15, 1.20))
    for (n, dx, w, d, hh, aid, asz, az, tid, tsz, tz) in docks:
        yf = -44.0 + d
        dz.box((dx, -44.0 + d / 2, hh / 2), (w, d, hh), M['trim'])
        wall_marker(dz, W, 'aruco_4x4_50', aid, asz, (dx, yf + 0.002, az), PI / 2,
                    'Dock %d front face, centre %.2f m above floor' % (n, az))
        wall_marker(dz, W, 'apriltag_36h11', tid, tsz, (dx, -44.0 + 0.002, tz), PI / 2,
                    'Wall above dock %d, centre %.2f m' % (n, tz))
        cz = 0.12 if n < 3 else 0.22
        for sx in (-0.12, 0.12):
            dz.box((dx + sx, yf + 0.005, cz), (0.08, 0.01, 0.06), M['copper'])
        floors.add('copper', dx - 0.2, yf, dx + 0.2, yf + 0.3, 0.007)
        for sx in (-0.4, 0.4):
            floors.add('white', dx + sx - 0.03, yf + 0.3, dx + sx + 0.03, yf + 3.5, 0.007)
        floors.add('white', dx - 0.4, yf + 0.55, dx + 0.4, yf + 0.6, 0.007)
        # logo on the dock backboard (wall), 1.0 m on the +x side of the dock (left, seen from the approach
        # lane); clear of the ArUco plate and the AprilTag (re-checked with markers.py)
        logo.wall_logo(brand, (dx + 1.0, -43.996, 0.75 if n < 3 else 0.9), PI / 2, 0.9,
                       name='dock_%d_logo' % n)
        zone(W, 'dock_%d' % n, dx, -40.5, 0.02, -PI / 2,
             'Dock %d approach lane, 3.25 m from the dock face, facing it; ArUco %d (%.2f m) at %.2f m, '
             'tag36h11 %d above' % (n, aid, asz, az, tid))
    sign(models, 'docking', 'docking', -37.5, -41.0, 0.0)
    models.append(dz)


def pg_drone_pad(ctx):
    """Drone pad (0, 24) with nested ArUco 16 / 3 and an AprilTag target."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    # ------------------------------------------------------------------ drone pad
    pad = Model('drone_pad')
    pad.box((0, 24.0, 0.025), (2.0, 2.0, 0.05), M['pad'])
    floor_marker(pad, W, 'landing_pad_aruco16_with_3.png', None, (0, 24.0, 0.0505), 1.6,
                 'Drone pad (0, 24), flat', [('aruco_4x4_50', 16, 1.2)], logo_at=None)
    MARKER_TABLE.append((W, 'aruco_4x4_50', 3, 0.15, 'Drone pad centre, nested inside ArUco 16 (close range)'))
    pad.box((2.5, 23.94, 0.015), (0.6, 0.72, 0.03), M['pad'])     # 0.12 m longer south: room for the logo
    floor_marker(pad, W, 'apriltag_36h11_id5.png', None, (2.5, 24.0, 0.0305), 0.5,
                 'Secondary pad (2.5, 24)', [('apriltag_36h11', 5, 0.40)])
    # white logo on the 0.2 m dark rim south of the ArUco 16 texture (outside its quiet zone)
    logo.floor_logo(brand, (0.0, 23.1, 0.0505), 0.0, 0.42, 'horizontal_white', name='drone_pad_logo')
    models.append(pad)
    sign(models, 'drone_pad', 'drone_pad', -1.8, 22.2, -PI / 2)
    zone(W, 'drone_pad', 0.0, 24.0, 0.05, 0.0, 'Drone landing pad centre (pad top at 0.05 m)')
    zone(W, 'drone_pad_view', 0.0, 20.5, 0.02, PI / 2, 'Ground robot 3.5 m south of the drone pad, facing it')


# ------------------------------------------------------------------ farm helpers

FARM_ARUCO = {'lettuce': (22, 23, 24, 25, 26, 27), 'corn': (28, 29, 33), 'orchard': (34, 35, 36),
              'beds': (37, 38, 39), 'vineyard': (7, 8), 'crates': (4, 5, 6), 'drop': 48, 'kitchen': 49}


def mesh_cyl(mesh, p0, p1, r, seg=6):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0
    length = float(np.linalg.norm(d))
    z = d / length
    x = np.cross([0, 0, 1], z) if abs(z[2]) < 0.99 else np.array([1.0, 0, 0])
    x = x / np.linalg.norm(x)
    mesh.cylinder(tuple((p0 + p1) / 2), r, length, rpy_of(np.column_stack([x, np.cross(z, x), z])), seg)


def leaf(mesh, p0, p1, w):
    """Flat leaf segment p0 -> p1, width w, both faces (seen from above and below)."""
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0
    length = float(np.linalg.norm(d))
    v = d / length
    u = np.cross(v, [0, 0, 1])
    u = u / (np.linalg.norm(u) + 1e-12)
    c = tuple((p0 + p1) / 2)
    mesh.quad(c, u, v, w, length)
    mesh.quad(c, -u, v, w, length)


def row_post(m, W, mid, x, y, where, z=0.5, black=0.12):
    """Row-end post at (x, y) with an ArUco plate (and logo) at height z facing south (-y), towards the headland."""
    m.cyl((x, y + 0.045, (z + 0.15) / 2), 0.025, z + 0.15, M['post_wood'])
    wall_marker(m, W, 'aruco_4x4_50', mid, black, (x, y, z), -PI / 2, where)


def detach_plugin(child):
    """DetachableJoint: fixes model `child` to this (static) model's link at load; an Empty message on
    /farm/<child>/detach releases it, /farm/<child>/attach fixes it again where it is. The fruit models come
    later in the world file, so the plugin finds them on a later step (the warning for that is suppressed)."""
    return ('<plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">'
            '<parent_link>link</parent_link><child_model>%s</child_model><child_link>link</child_link>'
            '<detach_topic>/farm/%s/detach</detach_topic><attach_topic>/farm/%s/attach</attach_topic>'
            '<output_topic>/farm/%s/state</output_topic><suppress_child_warning>true</suppress_child_warning>'
            '</plugin>' % (child, child, child, child))


def apple(name, pos, mat):
    """Sphere visual r APPLE_R; box collision (side 1.75 r) so a released apple does not roll away (DART has
    no rolling resistance: a sphere on the ground keeps rolling)."""
    m = Model(name, pos, static=False)
    r, mass = spec.APPLE_R, spec.APPLE_MASS
    b = 1.75 * r
    m.box((0, 0, 0), (b, b, b), visual=False, surf=surface(1.2))
    m.sph((0, 0, 0), r, M[mat], collide=False)
    m.cyl((0, 0, r + 0.008), 0.003, 0.02, M['stem'], collide=False)
    i = 0.4 * mass * r * r
    m.set_inertial(mass, i, i, i)
    return m


def strawberry(name, pos, yaw):
    """Box collision (does not roll), berry-shaped visual: red sphere + green calyx."""
    m = Model(name, tuple(pos) + (0, 0, yaw), static=False)
    m.box((0, 0, 0), (0.026, 0.026, 0.03), visual=False, surf=surface(1.2))
    m.sph((0, 0, -0.001), 0.016, M['strawberry'], collide=False)
    m.cyl((0, 0, 0.0145), 0.011, 0.004, M['straw_leaf'], collide=False)
    m.set_inertial(spec.STRAW_MASS, *box_inertia(spec.STRAW_MASS, 0.026, 0.026, 0.03))
    return m


def grape_cluster(name, pos):
    m = Model(name, pos, static=False)
    m.box((0, 0, 0), (0.07, 0.07, 0.11), visual=False, surf=surface(1.2))
    for k, (dx, dy, dz) in enumerate(((0, 0, 0.035), (0.022, 0, 0.03), (-0.022, 0, 0.03), (0, 0.022, 0.03),
                                      (0, -0.022, 0.03), (0.011, 0.011, 0.0), (-0.011, -0.011, 0.0),
                                      (0.011, -0.011, -0.002), (-0.011, 0.011, -0.002), (0, 0, -0.035))):
        m.sph((dx, dy, dz), 0.019, M['grape'], collide=False)
    m.cyl((0, 0, 0.062), 0.003, 0.03, M['stem'], collide=False)
    m.set_inertial(spec.GRAPE_MASS, *box_inertia(spec.GRAPE_MASS, 0.07, 0.07, 0.11))
    return m


def harvest_crate(W, name, x, y, mid, where):
    """Open plastic harvest crate (dynamic, 0.8 kg), 0.5 x 0.35 x 0.28 m, ArUco on the south side. Placed 2 mm
    above the ground and held there by a DetachableJoint (see pg_farm) until /farm/<name>/detach."""
    m = Model(name, (x, y, 0.002), static=False)
    cl, cw, ch, t = 0.5, 0.35, 0.28, 0.012
    m.box((0, 0, t / 2), (cl, cw, t), M['crate_blue'], surf=surface(0.9))
    for sx in (-1, 1):
        m.box((sx * (cl / 2 - t / 2), 0, ch / 2), (t, cw, ch), M['crate_blue'])
        m.box((0, sx * (cw / 2 - t / 2), ch / 2), (cl, t, ch), M['crate_blue'])
    wall_marker(m, W, 'aruco_4x4_50', mid, 0.09, (0, -cw / 2 - 0.002, 0.17), -PI / 2, where)
    m.set_inertial(0.8, *box_inertia(0.8, cl, cw, ch), com=(0, 0, 0.1))
    return m


def pg_farm(ctx):
    """Rover Land farm (x -54..-12, y 24..53, north of the apartment): crop rows, corn, apple orchard,
    strawberry beds, vineyard, harvest crates; fruit drop table at the apartment door and a crate in its
    kitchen. Pickable fruit are small dynamic models; hanging ones are held by DetachableJoint."""
    W, models, dyn, lights, floors, brand, rnd, extra_includes = ctx.unpack()
    S = spec
    fm = Model('farm_field')                 # ridges, beds, corn and trellis lines, row posts, markers
    orch = Model('farm_orchard')             # trunks; parent of the hanging apples
    vine = Model('farm_vineyard')            # trellis rows; parent of the grape clusters
    fb = Batch('pg', 'farm', uv=False)               # all foliage and decoration fruit: visual only
    soil = Mesh()                            # soil-textured ridge and bed bodies
    mulch = Mesh()
    y0, L = S.FARM_ROW_Y0, S.FARM_ROW_LEN

    # ---------------------------------------------------------------- tracks and entrance
    floors.add('gravel_track.png', -14.75, 17.7, -13.25, 26.0, 0.004, 2.0)     # from the apartment walk
    floors.add('gravel_track.png', -53.0, 26.0, -13.25, 28.0, 0.004, 2.0)      # headland track
    gate = Model('farm_gate')
    for gx in (-15.75, -12.25):
        gate.cyl((gx, 24.5, 1.9), 0.08, 3.8, M['pole'])
    gate.box((-14.0, 24.5, 2.85), (3.6, 0.06, 1.7), visual=False)
    logo.panel(gate, (-14.0, 24.5, 2.85), PI / 2, (0.06, 3.6, 1.7), name='farm_gate_panel')
    for sgn in (-1, 1):
        logo.wall_face(gate, (-14.0, 24.5 + sgn * 0.0315, 2.85), sgn * PI / 2, 3.2, 1.6, 'rr_logo_farm_gate.png',
                       name='farm_gate_face_%d' % (sgn + 1), emissive=(0.12, 0.12, 0.12))
    models.append(gate)
    sign(models, 'farm', 'farm', -16.2, 22.6, -PI / 2)
    zone(W, 'farm_entrance', -14.0, 21.5, 0.02, PI / 2,
         'Farm track 3 m south of the ROVER LAND FARM gate (2.0 m clear under the panel), facing north; '
         'the track joins the apartment walk at y 17.7')

    # ---------------------------------------------------------------- crop rows (lettuce on ridges)
    floors.add('soil.png', -25.0, 30.3, -15.2, y0 + L + 0.6, 0.005, 2.0)
    xl0 = -16.0
    for i in range(S.LETTUCE_ROWS):
        x = xl0 - i * S.LETTUCE_PITCH
        c, sz = (x, y0 + L / 2, S.RIDGE_H / 2), (S.RIDGE_W, L, S.RIDGE_H)
        soil.box(c, sz, tile=1.0)
        fm.box(c, sz, visual=False, surf=surface(0.8))
        gap = rnd.uniform(y0 + 3, y0 + L - 3)          # one longer gap per row (3 plants)
        y = y0 + 0.2
        while y < y0 + L - 0.15:
            if rnd.random() >= 0.06 and abs(y - gap) > 0.5:
                px, py, r = x + rnd.uniform(-0.02, 0.02), y + rnd.uniform(-0.04, 0.04), rnd.uniform(0.11, 0.15)
                fb.get('lettuce').sphere((px, py, S.RIDGE_H + 0.035), r, scale=(1, 1, 0.55), seg=7, rings=3)
                fb.get('lettuce_in').sphere((px, py, S.RIDGE_H + 0.08), r * 0.55, scale=(1, 1, 0.75), seg=5, rings=2)
            y += 0.33
        row_post(fm, W, FARM_ARUCO['lettuce'][i], x, y0 - 0.45,
                 'Farm crop row %d (lettuce ridge, x %g), south end post, centre 0.5 m, faces the headland' % (i + 1, x))
    zone(W, 'crop_rows', xl0 - S.LETTUCE_PITCH / 2, y0 - 1.2, 0.02, PI / 2,
         'South end of the furrow between lettuce ridges 1 and 2 (%g m clear between %g m ridges, %g m high), '
         'facing down the %g m row (+y)' % (round(S.furrow_w(), 2), S.RIDGE_W, S.RIDGE_H, L))
    sign(models, 'crop_rows', 'crop_rows', -15.0, y0 - 1.0, -PI / 2)

    # ---------------------------------------------------------------- corn rows
    xc0 = -22.4
    for j in range(S.CORN_ROWS):
        x = xc0 - j * S.CORN_PITCH
        fm.box((x, y0 + L / 2, 0.9), (0.06, L, 1.8), visual=False)        # the stalk line, one shape per row
        y = y0 + 0.12
        while y < y0 + L - 0.1:
            if rnd.random() >= 0.05:
                px, py = x + rnd.uniform(-0.025, 0.025), y + rnd.uniform(-0.04, 0.04)
                h = rnd.uniform(*S.CORN_H)
                mesh_cyl(fb.get('corn_stalk'), (px, py, 0), (px, py, h), 0.013, seg=5)
                mesh_cyl(fb.get('tassel'), (px, py, h), (px, py, h + 0.18), 0.012, seg=3)
                a0 = rnd.uniform(0, 2 * PI)
                nl = 6
                for k in range(nl):
                    z = h * (0.22 + 0.62 * k / (nl - 1))
                    a = a0 + k * PI + rnd.uniform(-0.5, 0.5)     # alternate sides of the stalk
                    ca, sa = math.cos(a), math.sin(a)
                    l1, l2 = rnd.uniform(0.2, 0.27), rnd.uniform(0.24, 0.32)
                    p0 = np.array([px, py, z])
                    p1 = p0 + l1 * np.array([ca * 0.82, sa * 0.82, 0.57])
                    p2 = p1 + l2 * np.array([ca * 0.9, sa * 0.9, -0.42])
                    leaf(fb.get('corn_leaf'), p0, p1, 0.075)
                    leaf(fb.get('corn_leaf'), p1, p2, 0.06)
                ez = h * 0.5
                mesh_cyl(fb.get('tassel'), (px, py, ez), (px + 0.05 * math.cos(a0), py + 0.05 * math.sin(a0), ez + 0.18),
                         0.024, seg=4)
            y += 0.22
        row_post(fm, W, FARM_ARUCO['corn'][j], x, y0 - 0.45,
                 'Farm corn row %d (x %g), south end post, centre 0.5 m, faces the headland' % (j + 1, x))
    zone(W, 'corn_rows', xc0 - S.CORN_PITCH / 2, y0 - 1.2, 0.02, PI / 2,
         'South end of the aisle between corn rows 1 and 2 (stalk lines %g m apart, leaves reach into the aisle, '
         'plants %g-%g m), facing +y' % (S.CORN_PITCH, S.CORN_H[0], S.CORN_H[1]))
    sign(models, 'corn_rows', 'corn_rows', -25.3, y0 - 1.0, -PI / 2)

    # ---------------------------------------------------------------- apple orchard
    xo0, yo0 = -29.0, 32.5
    n_apple = 0
    for r in range(S.TREE_ROWS):
        x = xo0 - r * S.TREE_ROW_PITCH
        amat = 'apple_green' if r == S.TREE_ROWS - 1 else 'apple_red'
        floors.add('soil.png', x - 0.6, yo0 - 1.2, x + 0.6, yo0 + (S.TREES_PER_ROW - 1) * S.TREE_PITCH + 1.2, 0.005, 2.0)
        for k in range(S.TREES_PER_ROW):
            tx, ty = x + rnd.uniform(-0.05, 0.05), yo0 + k * S.TREE_PITCH + rnd.uniform(-0.1, 0.1)
            orch.cyl((tx, ty, 0.5), 0.07, 1.0, M['trunk'])
            cz, rx, rz = 1.65, 0.85, 1.15                # canopy envelope (ellipsoid)
            fb.get('canopy').sphere((tx, ty, cz), 0.76, scale=(1, 1, 1.35), seg=10, rings=6)
            for b in range(7):
                az, el = rnd.uniform(0, 2 * PI), rnd.uniform(-0.6, 0.9)
                bc = (tx + 0.5 * rx * math.cos(az) * math.cos(el), ty + 0.5 * rx * math.sin(az) * math.cos(el),
                      cz + 0.5 * rz * math.sin(el))
                fb.get('canopy2').sphere(bc, rnd.uniform(0.3, 0.4), seg=7, rings=4)
            for b in range(4):                            # lower scaffold branches the low apples hang from
                az = b * PI / 2 + rnd.uniform(-0.4, 0.4)
                mesh_cyl(fb.get('trunk'), (tx, ty, 0.85), (tx + 0.62 * math.cos(az), ty + 0.62 * math.sin(az), 1.05),
                         0.025, seg=5)

            def surf_pt(az, z, out=0.03):
                q = max(0.0, 1 - ((z - cz) / rz) ** 2)
                rr = (max(0.45, rx * math.sqrt(q)) if z < cz else rx * math.sqrt(q)) + out
                return tx + rr * math.cos(az), ty + rr * math.sin(az), z
            for d in range(10):                           # decoration apples (visual only)
                az, z = rnd.uniform(0, 2 * PI), rnd.uniform(0.95, 2.1)
                fb.get(amat).sphere(surf_pt(az, z, -0.05), 0.038, seg=6, rings=3)
            for d in range(2):                            # decoration windfalls on the grass
                az, rr = rnd.uniform(0, 2 * PI), rnd.uniform(0.5, 1.1)
                fb.get(amat).sphere((tx + rr * math.cos(az), ty + rr * math.sin(az), 0.037), 0.038, seg=6, rings=3)
            for side in (0.0, PI):                        # pickable: one on each aisle side
                n_apple += 1
                name = 'apple_%02d' % n_apple
                p = surf_pt(side + rnd.uniform(-0.6, 0.6), rnd.uniform(*S.APPLE_Z))
                dyn.append(apple(name, p, amat))
                orch.extra += detach_plugin(name)
                mesh_cyl(fb.get('stem'), (p[0], p[1], p[2] + 0.04), (p[0], p[1], p[2] + 0.1), 0.004, seg=4)
        row_post(fm, W, FARM_ARUCO['orchard'][r], x, yo0 - 2.0,
                 'Farm orchard tree row %d (x %g), south end post, centre 0.5 m, faces the headland' % (r + 1, x))
    # pickable windfalls in the soil strips under the trees, 0.6 m off the row line: a held apple is an immovable
    # obstacle, so none lies in the aisles a robot drives along
    for g, (gx, gy) in enumerate(((-29.6, 34.2), (-33.0, 41.0), (-37.4, 37.6))):
        name = 'apple_ground_%d' % (g + 1)       # held 2 mm above the grass, like the hanging ones
        dyn.append(apple(name, (gx, gy, 0.875 * spec.APPLE_R + 0.002), 'apple_red'))
        orch.extra += detach_plugin(name)
    zone(W, 'orchard', xo0 - S.TREE_ROW_PITCH / 2, yo0 - 2.5, 0.02, PI / 2,
         'South end of the aisle between apple tree rows 1 and 2 (rows %g m apart, trees every %g m, canopy about '
         '1.7 m wide), facing +y; %d pickable apples at %g-%g m' % (S.TREE_ROW_PITCH, S.TREE_PITCH, n_apple,
                                                                   S.APPLE_Z[0], S.APPLE_Z[1]))
    sign(models, 'orchard', 'orchard', -27.4, y0 - 1.0, -PI / 2)

    # ---------------------------------------------------------------- strawberry beds
    xs0, ys0 = -42.5, 32.0
    n_straw = 0
    floors.add('soil.png', xs0 - (S.BED_N - 1) * S.BED_PITCH - 1.0, ys0 - 0.6, xs0 + 1.0, ys0 + S.BED_LEN + 0.6,
               0.005, 2.0)
    for b in range(S.BED_N):
        x = xs0 - b * S.BED_PITCH
        c = (x, ys0 + S.BED_LEN / 2, S.BED_H / 2)
        fm.box(c, (S.BED_W, S.BED_LEN, S.BED_H), visual=False, surf=surface(0.9))
        soil.box((x, ys0 + S.BED_LEN / 2, S.BED_H / 2 - 0.002), (S.BED_W - 0.004, S.BED_LEN - 0.004, S.BED_H - 0.004),
                 tile=1.0)
        hw, ym = S.BED_W / 2, ys0 + S.BED_LEN / 2
        mulch.quad((x, ym, S.BED_H + 0.002), (1, 0, 0), (0, 1, 0), S.BED_W + 0.01, S.BED_LEN, (1, S.BED_LEN / 2))
        for sx in (-1, 1):       # film draped down the long sides to 8 cm above the soil
            hz = S.BED_H - 0.08
            u = (0, sx, 0)           # normal u x z points out of the bed
            mulch.quad((x + sx * (hw + 0.003), ym, 0.08 + hz / 2 + 0.002), u, (0, 0, 1), S.BED_LEN, hz,
                       (S.BED_LEN / 2, 0.15))
        for line in (-0.2, 0.2):
            y = ys0 + 0.25
            while y < ys0 + S.BED_LEN - 0.2:
                if rnd.random() >= 0.05:
                    px, py = x + line + rnd.uniform(-0.02, 0.02), y + rnd.uniform(-0.03, 0.03)
                    fb.get('straw_leaf').sphere((px, py, S.BED_H + 0.05), rnd.uniform(0.1, 0.12),
                                                scale=(1, 1, 0.5), rpy=(0, 0, rnd.uniform(0, PI)), seg=6, rings=3)
                    for q in range(int(rnd.integers(0, 3))):          # decoration berries
                        if rnd.random() < 0.5:                         # hanging over the bed side
                            sx = 1 if line > 0 else -1
                            bp = (x + sx * (hw + 0.018), py + rnd.uniform(-0.1, 0.1), S.BED_H - rnd.uniform(0.03, 0.12))
                        else:
                            a = rnd.uniform(0, 2 * PI)
                            bp = (px + 0.11 * math.cos(a), py + 0.11 * math.sin(a), S.BED_H + 0.016)
                        fb.get('strawberry').sphere(bp, 0.015, scale=(1, 1, 1.25), seg=5, rings=3)
                y += 0.3
        for k in range(20):      # pickable berries on the film along both outer edges
            # held by a DetachableJoint 2 mm above the bed (no resting contact: 60 resting bodies cost the
            # Pro about 0.15 RTF, the joints almost nothing); after the detach message it drops onto the film
            n_straw += 1
            name = 'strawberry_%02d' % n_straw
            sx = 1 if k % 2 else -1
            py = ys0 + 0.45 + k * 0.55 + rnd.uniform(-0.05, 0.05)
            dyn.append(strawberry(name, (x + sx * 0.335, py, S.BED_H + 0.0175), rnd.uniform(-PI, PI)))
            fm.extra += detach_plugin(name)
        row_post(fm, W, FARM_ARUCO['beds'][b], x, ys0 - 0.6,
                 'Farm strawberry bed %d (x %g), south end post, centre 0.6 m, faces the headland' % (b + 1, x), z=0.6)
    zone(W, 'strawberry_beds', xs0 - S.BED_PITCH / 2, ys0 - 1.2, 0.02, PI / 2,
         'South end of the aisle between strawberry beds 1 and 2 (beds %g m wide, %g m high, %g m clear between), '
         'facing +y; %d pickable berries on the bed edges' % (S.BED_W, S.BED_H, S.BED_PITCH - S.BED_W, n_straw))
    sign(models, 'strawberries', 'strawberries', -41.0, ys0 - 1.6, -PI / 2)

    # ---------------------------------------------------------------- vineyard (trellis)
    xv0, yv0, yv1 = -50.0, 32.0, 47.0
    n_grape = 0
    for v in range(2):
        x = xv0 - v * 2.5
        floors.add('soil.png', x - 0.45, yv0 - 0.5, x + 0.45, yv1 + 0.5, 0.005, 2.0)
        vine.box((x, (yv0 + yv1) / 2, 0.85), (0.12, yv1 - yv0 + 0.1, 1.7), visual=False)
        for py in np.arange(yv0, yv1 + 0.01, 3.0):
            fb.get('post_wood').box((x, py, 0.9), (0.08, 0.08, 1.8))
        for wz in (0.8, 1.2, 1.6):
            fb.get('steel').box((x, (yv0 + yv1) / 2, wz), (0.006, yv1 - yv0, 0.006))
        for py in np.arange(yv0 + 0.5, yv1 - 0.4, 1.0):
            px = x + rnd.uniform(-0.02, 0.02)
            mesh_cyl(fb.get('trunk'), (px, py, 0), (px, py, 0.8), 0.03, seg=5)
            for q in range(3):
                fb.get('vine_leaf').sphere((x + rnd.uniform(-0.05, 0.05), py + rnd.uniform(-0.4, 0.4), rnd.uniform(1.0, 1.55)),
                                           rnd.uniform(0.22, 0.3), scale=(0.75, 1.5, 0.9), seg=8, rings=4)
            for q in range(3):           # decoration clusters
                gx = x + (0.16 if rnd.random() < 0.5 else -0.16)
                gy, gz = py + rnd.uniform(-0.4, 0.4), rnd.uniform(0.85, 1.05)
                for dx, dy, dz in ((0.018, 0, 0.025), (-0.018, 0, 0.025), (0, 0.015, -0.005), (0, -0.003, -0.035)):
                    fb.get('grape').sphere((gx + dx, gy + dy, gz + dz), 0.02, seg=4, rings=3)
        for k, py in enumerate((34.0, 37.0, 40.0, 43.0)):     # pickable clusters, both sides, below the canopy
            n_grape += 1
            name = 'grape_%02d' % n_grape
            dyn.append(grape_cluster(name, (x + (0.2 if k % 2 else -0.2), py + 0.5, 0.95)))
            vine.extra += detach_plugin(name)
        row_post(fm, W, FARM_ARUCO['vineyard'][v], x, yv0 - 0.8,
                 'Farm vineyard row %d (x %g), south end post, centre 0.5 m, faces the headland' % (v + 1, x))
    zone(W, 'vineyard', xv0 - 1.25, yv0 - 1.5, 0.02, PI / 2,
         'South end of the aisle between the two trellis rows (2.5 m apart, posts every 3 m, wires 0.8/1.2/1.6 m), '
         'facing +y; %d pickable grape clusters at 0.95 m' % n_grape)
    sign(models, 'vineyard', 'vineyard', -48.6, yv0 - 1.6, -PI / 2)

    # ---------------------------------------------------------------- harvest crates (headland, north of the track)
    for k, (cx, cy) in enumerate(((-26.6, 29.2), (-40.0, 29.2), (-47.6, 29.2))):
        mid = FARM_ARUCO['crates'][k]
        # held by a DetachableJoint, not resting: three resting crates cost the Pro about 0.1 RTF
        dyn.append(harvest_crate(W, 'harvest_crate_%d' % (k + 1), cx, cy, mid,
                                 'Farm harvest crate %d (dynamic, 0.8 kg, held in place until /farm/harvest_crate_%d/detach), '
                                 'south side, centre 0.17 m' % (k + 1, k + 1)))
        fm.extra += detach_plugin('harvest_crate_%d' % (k + 1))
    zone(W, 'harvest_crates', -40.0, 27.0, 0.02, PI / 2,
         'On the headland track, facing harvest crate 2 (ArUco %d) 2.2 m ahead; crates 1 and 3 at x -26.6 and -47.6'
         % FARM_ARUCO['crates'][1])
    sign(models, 'harvest', 'harvest', -38.9, 29.6, -PI / 2)

    # ---------------------------------------------------------------- fruit drop at the apartment
    dp = Model('fruit_drop')
    tx, ty, th = -17.2, 15.55, 0.6
    table(dp, tx, ty, 0.8, 0.5, th, top_mat='wood_light')
    for sx, sy, px, py in ((0.5, 0.012, 0, 0.169), (0.5, 0.012, 0, -0.169), (0.012, 0.35, 0.244, 0),
                           (0.012, 0.35, -0.244, 0)):
        dp.box((tx + px, ty + py, th + 0.05), (sx, sy, 0.1), M['crate_blue'])       # tray rim on the table top
    dp.box((tx, ty + 0.235, th - 0.17), (0.7, 0.02, 0.26), M['wood_light'])          # front skirt (marker)
    wall_marker(dp, W, 'aruco_4x4_50', FARM_ARUCO['drop'], 0.12, (tx, ty + 0.247, th - 0.17), PI / 2,
                'Apartment fruit drop table (0.6 m) by the front door, front skirt facing the walk, centre 0.43 m')
    kx, ky = -27.45, 13.3                     # kitchen fruit crate (static) in the kitchen's east corner
    dp.box((kx, ky, 0.006), (0.4, 0.5, 0.012), M['crate_blue'])
    for sx, sy, px, py in ((0.4, 0.012, 0, 0.244), (0.4, 0.012, 0, -0.244), (0.012, 0.5, 0.194, 0),
                           (0.012, 0.5, -0.194, 0)):
        dp.box((kx + px, ky + py, 0.15), (sx, sy, 0.3), M['crate_blue'])
    wall_marker(dp, W, 'aruco_4x4_50', FARM_ARUCO['kitchen'], 0.10, (kx - 0.202, ky, 0.17), PI,
                'Apartment kitchen fruit crate (static, 0.3 m), west side, centre 0.17 m')
    models.append(dp)
    sign(models, 'fruit_drop', 'fruit_drop', -16.3, 15.6, PI / 2)
    zone(W, 'fruit_drop', -17.2, 17.0, 0.02, -PI / 2,
         'On the apartment walk facing the fruit drop table (top 0.6 m, ArUco %d) 1.2 m ahead; the farm track joins '
         'the walk 3 m east' % FARM_ARUCO['drop'])

    # ---------------------------------------------------------------- assemble
    fm.mesh(soil.write('pg_farm_soil'), textured('soil.png', 0.95), name='soil_bodies')
    fm.mesh(mulch.write('pg_farm_mulch'), textured('mulch.png', 0.35), name='mulch_film')
    fb.attach(fm)
    models += [fm, orch, vine]
    logo.floor_logo(brand, (-14.0, 22.9, 0.006), 0.0, 1.2, name='farm_track_logo')


def proving_ground():
    c = Ctx('rover_proving_ground', Floors('pg'), seed=7)
    c.models.append(ground(130, 112, (10, -2), 'grass.png', 4.0, 'pg_ground'))
    for area in (pg_hub, pg_mobility_a, pg_mobility_b, pg_warehouse, pg_apartment, pg_humanoid, pg_docking,
                 pg_drone_pad, pg_farm):
        area(c)
    c.models.append(c.floors.model())
    c.models.append(c.brand)
    return c.W, c.models, c.dyn, c.lights, ''.join(c.extra)


def write_world(W, models, dyn, lights, extra=''):
    out = [world_header(W, desc=DESC.get(W, ''))]
    out += lights
    out += [m.xml() for m in models]
    out += [m.xml() for m in dyn]
    out.append(extra)
    out.append('</world>\n</sdf>\n')
    os.makedirs(WORLDS, exist_ok=True)
    path = os.path.join(WORLDS, W + '.sdf')
    with open(path, 'w') as fh:
        fh.write(''.join(out))
    return path


def write_zones():
    path = os.path.join(WORLDS, 'zones.yaml')
    with open(path, 'w') as fh:
        fh.write('# Spawn zones for world.launch.py (generated by worlds/generator/gen_worlds.py).\n'
                 '# x, y, z: metres in the world frame; yaw: rad. z is the surface height + clearance.\n')
        for w in sorted(ZONES):
            short = w.replace('rover_', '')
            fh.write('%s:\n' % short)
            for (n, x, y, z, yaw, d) in ZONES[w]:
                fh.write('  %s: {x: %s, y: %s, z: %s, yaw: %s, description: "%s"}\n'
                         % (n, f(x), f(y), f(z), f(round(yaw, 4)), d.replace('"', "'")))
    return path


def write_marker_table():
    path = os.path.join(WORLDS, 'markers.yaml')
    with open(path, 'w') as fh:
        fh.write('# Fiducial markers placed in the worlds (generated). size_m = black square side.\n')
        for (w, fam, mid, size, where) in sorted(MARKER_TABLE, key=lambda t: (t[0], t[1], t[2])):
            fh.write('- {world: %s, family: %s, id: %d, size_m: %s, where: "%s"}\n' % (w, fam, mid, f(size), where))
    return path


def main():
    import sidewalk
    logo.write_model()
    W, models, dyn, lights, extra = proving_ground()
    print(write_world(W, models, dyn, lights, extra))
    W2, models2, dyn2, lights2, extra2 = sidewalk.build(zone, sign, MARKER_TABLE, wall_marker, quad_visual)
    print(write_world(W2, models2, dyn2, lights2, extra2))
    print(write_zones())
    print(write_marker_table())
    import climb_world
    print(climb_world.write())
    import legacy_warehouse
    print(legacy_warehouse.build())


if __name__ == '__main__':
    main()
