"""rover_sidewalk: a street block with footpaths, curbs, curb ramps, crosswalks, an island,
street furniture, parked cars, a bus stop, slopes and walking pedestrians (gz actors).

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.
"""

import math

import numpy as np

import city
import logo
import spec
from sdfgen import (Floors, M, Mesh, Model, add_slope, f, ground, pose_str, surface,
                    textured)

PI = math.pi
W = 'rover_sidewalk'
RD_END = 59.5        # asphalt runs to the edge of the ground (scripted traffic enters there)
SW = 0.15            # sidewalk / curb height
ROAD = 5.0           # road half width (two 3 m lanes + two 2 m parking lanes)
RAMP_RUN = 1.8       # curb ramp run (1:12)
CW_A = (-1.5, 1.5)   # crosswalk A x range (with island)
CW_B = (-26.5, -23.5)
DRIVE = (12.0, 16.0)  # driveway x range (south)
DRIVE_RUN = 1.2
ISLAND_HW = 0.6      # traffic island half width (1.2 m island, 2.4 m travel lanes beside it)
# The MaleVisitorWalk clip renders 0.88 m too low in gz-sim 8 (the MaleVisitorPhone clips do not): its
# waypoints are raised by this much. Measured by rendering both walk clips side by side on a plane and
# comparing the lowest shoe pixel with the ground line (0.86 sinks, 0.90 floats, 0.88 matches the phone walker).
MALE_VISITOR_WALK_Z = 0.88


def slab_segments(cuts, x0=-45.0, x1=45.0):
    segs, pos = [], x0
    for (a, b) in sorted(cuts):
        segs.append((pos, a))
        pos = b
    segs.append((pos, x1))
    return segs


def car(name, x, y, yaw, mat):
    m = Model(name, (x, y, 0, 0, 0, yaw))
    m.box((0, 0, 0.675), (4.4, 1.8, 0.75), M[mat])
    m.box((-0.2, 0, 1.325), (2.4, 1.6, 0.55), M['car_glass'])
    m.box((-0.2, 0, 1.61), (2.3, 1.55, 0.03), M[mat], collide=False)
    for wx in (-1.4, 1.4):
        for wy in (-0.8, 0.8):
            m.cyl((wx, wy, 0.32), 0.32, 0.22, M['tyre'], rpy=(PI / 2, 0, 0))
    for wy in (-0.6, 0.6):
        m.box((2.2, wy, 0.8), (0.02, 0.25, 0.1), M['lamp'], collide=False)
    return m


def light_pole(m, x, y, side):
    m.cyl((x, y, SW + 3.0), 0.08, 6.0, M['pole'])
    m.cyl_between((x, y, SW + 5.9), (x, y - side * 1.5, SW + 6.0), 0.04, M['pole'], collide=False)
    m.box((x, y - side * 1.6, SW + 5.95), (0.5, 0.25, 0.1), M['lamp'], collide=False)


def bench(m, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    def P(dx, dy, z):
        return (x + c * dx - s * dy, y + s * dx + c * dy, z)
    m.box(P(0, 0, SW + 0.43), (0.45, 1.6, 0.05), M['bench_wood'], rpy=(0, 0, yaw))
    m.box(P(-0.22, 0, SW + 0.7), (0.05, 1.6, 0.4), M['bench_wood'], rpy=(0, 0, yaw))
    for dy in (-0.7, 0.7):
        m.box(P(0, dy, SW + 0.21), (0.4, 0.06, 0.42), M['pole'], rpy=(0, 0, yaw))


def bin_(m, x, y):
    m.cyl((x, y, SW + 0.45), 0.25, 0.9, M['bin_green'])


def tree(m, x, y, z0=SW):
    m.cyl((x, y, z0 + 1.2), 0.12, 2.4, M['wood_furn'])
    m.sph((x, y, z0 + 3.2), 1.3, M['leaf'], collide=False)


def walk_path(points, speed, pause=1.5, turn=1.0):
    """Waypoints (time, pose) for a there-and-back walk. points: [(x, y, z), ...].

    Pauses and turns are slow 5 cm shuffles. interpolate_x stays off: the root of these walk
    clips has (almost) no x travel, and gz-sim 8 SceneManager::ActorAnimationAt then loops
    `while (x > lastX) x -= lastX` for a very long time (the server stalls).
    """
    wps, t = [], 0.0
    seq = list(points) + list(points[::-1])[1:]
    prev_yaw = None
    for i in range(len(seq) - 1):
        a, b = np.array(seq[i], float), np.array(seq[i + 1], float)
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        d = b[:2] - a[:2]
        u = d / np.linalg.norm(d)
        if prev_yaw is None:
            wps.append((t, tuple(a) + (0, 0, yaw)))
        else:
            # turn (and pause at the ends) while shuffling 5 cm along the new heading
            dwell = turn + (pause if abs(((yaw - prev_yaw) + PI) % (2 * PI) - PI) > 3.0 else 0.0)
            t += dwell
            a = a.copy()
            a[:2] += u * 0.05
            wps.append((t, tuple(a) + (0, 0, yaw)))
        t += float(np.linalg.norm(b[:2] - a[:2])) / speed
        wps.append((t, tuple(b) + (0, 0, yaw)))
        prev_yaw = yaw
    # back at the start: turn towards the first leg, shuffling 5 cm
    a0, b0 = np.array(seq[0], float), np.array(seq[1], float)
    yaw0 = math.atan2(b0[1] - a0[1], b0[0] - a0[0])
    t += turn + pause
    last = np.array(wps[-1][1][:3])
    u = (b0[:2] - a0[:2]) / np.linalg.norm(b0[:2] - a0[:2])
    last[:2] += u * 0.05
    wps.append((t, tuple(last) + (0, 0, yaw0)))
    return wps


def actor_xml(name, skin, anim, wps=None, static_pose=None, anim_name='walk', interp=False):
    s = '<actor name="%s">' % name
    if static_pose is not None:
        s += '<pose>%s</pose>' % pose_str(static_pose)
    s += '<skin><filename>%s</filename><scale>1.0</scale></skin>' % skin
    s += ('<animation name="%s"><filename>%s</filename><scale>1.0</scale><interpolate_x>%s'
          '</interpolate_x></animation>' % (anim_name, anim, 'true' if interp else 'false'))
    if wps:
        s += ('<script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>'
              '<trajectory id="0" type="%s">' % anim_name)
        for t, p in wps:
            s += '<waypoint><time>%s</time><pose>%s</pose></waypoint>' % (f(t), pose_str(p))
        s += '</trajectory></script>'
    return s + '</actor>\n'


def build(zone, sign, marker_table, wall_marker, quad_visual):
    models, dyn, lights = [], [], []
    floors = Floors('sw')
    models.append(ground(120, 80, (0, 0), 'grass.png', 4.0, 'sw_ground'))
    floors.add('asphalt.png', -RD_END, -ROAD, RD_END, ROAD, 0.003, 4.0)     # traffic enters / leaves at the ends

    blocks = Model('street_blocks')
    warn = Mesh()
    for side in (1, -1):
        cuts = [CW_A, CW_B] + ([DRIVE] if side < 0 else [])
        for (a, b) in slab_segments(cuts):
            ya, yb = side * ROAD, side * 30.0
            blocks.box(((a + b) / 2, (ya + yb) / 2, SW / 2), (b - a, abs(yb - ya), SW), M['concrete'],
                       surf=surface(0.9))
        for (a, b) in cuts:
            run = DRIVE_RUN if (a, b) == DRIVE else RAMP_RUN
            ya, yb = side * (ROAD + run), side * 30.0
            blocks.box(((a + b) / 2, (ya + yb) / 2, SW / 2), (b - a, abs(yb - ya), SW), M['concrete'],
                       surf=surface(0.9))
            ang = math.atan(SW / run)
            add_slope(blocks, ((a + b) / 2, side * ROAD, 0), side * PI / 2, ang, SW, b - a, M['concrete'],
                      thick=0.2, surf=surface(0.9))
            if (a, b) != DRIVE:
                # detectable-warning strip 0.1-0.7 m up the ramp, in the ramp plane, 3 mm above it
                d0, d1 = 0.1, 0.7
                ca, sa = math.cos(ang), math.sin(ang)
                dm = (d0 + d1) / 2
                n = np.array([0.0, -side * sa, ca])
                c = np.array([(a + b) / 2, side * (ROAD + dm), dm * math.tan(ang)]) + 0.003 * n
                warn.quad(tuple(c), (side, 0, 0), (0, side * ca, sa), b - a - 0.6, (d1 - d0) / ca)
        # top surfaces: curb, verge, footpath, frontage
        z = SW + 0.003
        def strip(tex, y0, y1, tile, zz=z, extra=()):
            merged = []
            for (a, b) in sorted(cuts + list(extra)):          # overlapping cuts (crossing B in the forecourt)
                if merged and a <= merged[-1][1]:
                    merged[-1] = (merged[-1][0], max(merged[-1][1], b))
                else:
                    merged.append((a, b))
            for (a, b) in slab_segments(merged):
                floors.add(tex, a, min(side * y0, side * y1), b, max(side * y0, side * y1), zz, tile)
            for (a, b) in cuts:
                if any(e0 <= a and b <= e1 for (e0, e1) in extra):
                    continue
                run = DRIVE_RUN if (a, b) == DRIVE else RAMP_RUN
                yy0 = max(y0, ROAD + run)
                if yy0 < y1:
                    floors.add(tex, a, min(side * yy0, side * y1), b, max(side * yy0, side * y1), zz, tile)
        strip('concrete.png', ROAD, ROAD + 0.15, 2.0)
        strip('grass.png', ROAD + 0.15, 6.3, 2.0)
        strip('pavers.png', 6.3, 9.0, 1.2)
        # frontage: paved shop forecourt (north) and house front paths (south) are cut out of the grass
        strip('grass.png', 9.0, 14.0, 3.0,
              extra=[(city.SHOP_X0, city.SHOP_X0 + city.SHOP_W * len(city.SHOPS))] if side > 0 else city.porch_path_cuts())
        for (a, b) in cuts:
            run = DRIVE_RUN if (a, b) == DRIVE else RAMP_RUN
            if run + ROAD < 6.3:
                floors.add('concrete.png', a, min(side * (ROAD + run), side * 6.3), b,
                           max(side * (ROAD + run), side * 6.3), z, 2.0)
    floors.add('concrete.png', DRIVE[0], -14.0, DRIVE[1], -9.0, SW + 0.004, 2.0)
    blocks.mesh(warn.write('sw_warning_strips'), M['yellow'], shadows=False, name='warning_strips')
    models.append(blocks)

    # island with a road-level cut-through for crosswalk A
    isl = Model('traffic_island')
    for (a, b) in ((-5.0, CW_A[0]), (CW_A[1], 5.0)):
        isl.box(((a + b) / 2, 0, SW / 2), (b - a, 2 * ISLAND_HW, SW), M['curb'])
        floors.add('grass.png', a + 0.15, -ISLAND_HW + 0.15, b - 0.15, ISLAND_HW - 0.15, SW + 0.003, 2.0)
    for x in (-4.7, -1.8, 1.8, 4.7):
        isl.cyl((x, 0, SW + 0.45), 0.1, 0.9, M['yellow'])
    models.append(isl)

    # markings
    for (a, b) in (CW_A, CW_B):
        yy = -ROAD + 0.25
        while yy < ROAD - 0.2:
            if not (a == CW_A[0] and -ISLAND_HW < yy + 0.5 and yy < ISLAND_HW):
                floors.add('white', a, yy, b, yy + 0.5, 0.006)
            yy += 1.0
        for sx in (a - 0.6, b + 0.3):
            floors.add('white', sx, -ROAD, sx + 0.3, ROAD, 0.006)
    x = -59.0
    while x < 59.0:
        if not (CW_A[0] - 6 < x < CW_A[1] + 4 or CW_B[0] - 2 < x < CW_B[1] + 1):
            floors.add('white', x, -0.06, x + 3.0, 0.06, 0.006)
        x += 6.0
    for sgn in (1, -1):
        floors.add('white', -RD_END, sgn * 3.0 - 0.05, RD_END, sgn * 3.0 + 0.05, 0.006)

    # parked cars
    cars = [(-40, 4.0, 'car_red'), (-34, 4.0, 'car_white'), (-17, 4.0, 'car_grey'), (-11, 4.0, 'car_blue'),
            (9, 4.0, 'car_white'), (21, 4.0, 'car_red'), (27, 4.0, 'car_grey'), (35, 4.0, 'car_blue'),
            (-38, -4.0, 'car_grey'), (-16, -4.0, 'car_red'), (6, -4.0, 'car_blue'), (22, -4.0, 'car_white'),
            (30, -4.0, 'car_grey')]
    for i, (cx, cy, mat) in enumerate(cars):
        # right-hand traffic: north side (y > 0) westbound, facing -x; south side eastbound, facing +x
        models.append(car('parked_car_%d' % i, cx, cy, PI if cy > 0 else 0.0, mat))

    # street furniture
    fu = Model('street_furniture')
    for side in (1, -1):
        for x in (-42, -30, -18, -6, 6, 18, 30, 42):
            light_pole(fu, x, side * 5.7, side)
    city.banners(fu, [(-30, 1), (-6, 1), (18, 1), (-18, -1), (6, -1), (30, -1)])
    bench(fu, -10.0, 8.6, -PI / 2)
    bench(fu, 6.0, 8.6, -PI / 2)
    bench(fu, -8.0, -8.6, PI / 2)
    bin_(fu, -8.8, 8.7)
    bin_(fu, 7.2, 8.7)
    bin_(fu, -6.6, -8.7)
    for i in range(3):
        x = 20.0 + 0.75 * i
        for dy in (-0.35, 0.35):
            fu.cyl((x, 8.55 + dy, SW + 0.4), 0.025, 0.8, M['steel'])
        fu.cyl_between((x, 8.2, SW + 0.8), (x, 8.9, SW + 0.8), 0.025, M['steel'])
    fu.cyl((-14.0, 5.8, SW + 0.3), 0.1, 0.6, M['red'])
    fu.cyl((-14.0, 5.8, SW + 0.65), 0.06, 0.1, M['red'])
    fu.box((-35.0, 8.75, SW + 0.6), (0.45, 0.45, 1.2), M['blue'])
    fu.box((23.4, 9.4, SW + 0.6), (0.9, 0.5, 1.2), M['concrete_dark'])
    for x in (-42, -28, -16, -4, 8, 20, 32):
        tree(fu, x, -11.5)
    # bus stop shelter (north, x 12-15)
    bx0, bx1, by0, by1 = 12.0, 15.0, 7.8, 9.0
    fu.box(((bx0 + bx1) / 2, (by0 + by1) / 2, SW + 2.5), (3.2, 1.4, 0.08), M['pole'])
    for px in (bx0, bx1):
        for py in (by0, by1):
            fu.box((px, py, SW + 1.25), (0.06, 0.06, 2.5), M['pole'])
    fu.box(((bx0 + bx1) / 2, by1, SW + 1.25), (3.0, 0.02, 2.0), M['glass'])
    for px in (bx0, bx1):
        fu.box((px, (by0 + by1) / 2 + 0.2, SW + 1.25), (0.02, 0.8, 2.0), M['glass'])
    fu.box(((bx0 + bx1) / 2, 8.7, SW + 0.45), (2.0, 0.4, 0.05), M['bench_wood'])
    fu.box(((bx0 + bx1) / 2, 8.7, SW + 0.22), (1.8, 0.05, 0.4), M['pole'])
    models.append(fu)
    # advertising panel at the east end of the shelter: Rover Robotics poster on both faces (posters visual only)
    brand = Model('rover_robotics_branding')
    ad_z = SW + 1.15
    brand.box((15.12, 8.45, ad_z), (0.1, 0.92, 1.72), M['pole'])     # collides; the posters are visual
    for sgn in (1, -1):
        logo.wall_face(brand, (15.12 + sgn * 0.0505, 8.45, ad_z), 0.0 if sgn > 0 else PI, 0.84, 1.6,
                       'rr_logo_ad_panel.png', name='bus_ad_%s' % ('east' if sgn > 0 else 'west'),
                       emissive=(0.15, 0.15, 0.15))
    # facade sign on the brick building north of the bus stop (x 10-22, facade at y 13.99)
    logo.panel(brand, (16.0, 13.955, SW + 4.3), -PI / 2, (0.05, 4.4, 1.7), name='facade_logo_panel')
    logo.wall_logo(brand, (16.0, 13.928, SW + 4.3), -PI / 2, 3.8, 'horizontal_white', name='facade_logo')
    city.branding(brand)
    models.append(brand)
    sign(models, 'bus_stop', 'bus_stop', 11.4, 6.6, -PI / 2, height=SW + 2.0)
    # US right-hand traffic: each sign on the right of the traffic it faces, before the crossing
    sign(models, 'ped_a_n', 'ped_crossing', 4.0, 5.6, 0.0, height=SW + 2.0)       # westbound, east of A
    sign(models, 'ped_a_s', 'ped_crossing', -4.0, -5.6, PI, height=SW + 2.0)      # eastbound, west of A
    # crosswalks A and B are signalised (city.signals); the STOP sign east of B was removed with that

    # plaza with a 1:12 ramp (handrails) and steps, north side
    pz = Model('plaza')
    hp = 0.6
    pz.box((30.0, 11.5, SW + hp / 2), (12.0, 4.0, hp), M['concrete'], surf=surface(0.9))
    floors.add('pavers.png', 24.0, 9.5, 36.0, 13.5, SW + hp + 0.003, 1.2)
    run = add_slope(pz, (24.0 - hp * 12.0, 10.5, SW), 0.0, math.atan(1 / 12.0), hp, 1.5, M['concrete'],
                    surf=surface(0.9))
    for sgn in (1, -1):
        yr = 10.5 + sgn * 0.7
        a, b = (24.0 - run, yr, SW + 0.9), (24.0, yr, SW + hp + 0.9)
        pz.cyl_between(a, b, 0.022, M['rail'])
        for p in (a, b):
            pz.cyl_between((p[0], p[1], p[2] - 0.9), p, 0.025, M['rail'])
    floors.add('pavers.png', 24.0 - run - 1.5, 9.0, 24.0 - run, 11.25, SW + 0.004, 1.2)   # link + landing
    for i in range(4):
        h = hp - i * 0.15
        pz.box((36.0 + 0.15 + i * 0.3, 11.5, SW + h / 2), (0.3, 4.0, h), M['stair'])
    for sgn in (1, -1):       # handrails on both sides of the steps, 0.9 m above the nosing line
        yr = 11.5 + sgn * 1.85
        pts = [(35.7, yr, SW + hp + 0.9), (36.0, yr, SW + hp + 0.9), (37.2, yr, SW + 0.9)]
        for a, b in zip(pts[:-1], pts[1:]):
            pz.cyl_between(a, b, 0.022, M['rail'])
        for (px, pzz) in ((35.7, SW + hp), (36.0, SW + hp), (37.2, SW)):
            pz.cyl_between((px, yr, pzz), (px, yr, pzz + 0.9), 0.025, M['rail'])
    models.append(pz)

    # grass berm (south frontage), 11 deg
    bm = Model('berm')
    ang, rise, y0, x0, x1 = 11 * math.pi / 180, 0.8, -9.2, -40.0, -30.0
    run = add_slope(bm, ((x0 + x1) / 2, y0, SW), -PI / 2, ang, rise, x1 - x0, M['grass_dark'], surf=surface(0.8),
                    visual=False)
    y1 = y0 - run
    wedge = Mesh()                     # solid grass wedge: top, back face and two side triangles
    sl = rise / math.sin(ang)
    wedge.quad(((x0 + x1) / 2, (y0 + y1) / 2, SW + rise / 2), (-1, 0, 0), (0, -math.cos(ang), math.sin(ang)),
               x1 - x0, sl, ((x1 - x0) / 3.0, sl / 3.0))
    wedge.quad(((x0 + x1) / 2, y1, SW + rise / 2), (1, 0, 0), (0, 0, 1), x1 - x0, rise, ((x1 - x0) / 3.0, rise / 3.0))
    t = run / 3.0
    wedge._add([(x0, y0, SW), (x0, y1, SW), (x0, y1, SW + rise)], [(0, 0), (t, 0), (t, rise / 3.0)], (-1, 0, 0))
    wedge._add([(x1, y0, SW), (x1, y1, SW + rise), (x1, y1, SW)], [(0, 0), (t, rise / 3.0), (t, 0)], (1, 0, 0))
    bm.mesh(wedge.write('sw_berm'), textured('grass.png', 0.95), name='berm_grass')
    models.append(bm)

    # buildings with facades facing the street
    bl = Model('buildings')
    fac = {}
    blds = [(-44, -30, 9, 'facade_brick'), (-28, -12, 6, 'facade_render'), (-10, 8, 12, 'facade_grey'),
            (10, 22, 6, 'facade_brick'), (24, 44, 9, 'facade_render')]
    for side in (1, -1):
        for (a, b, h, tex) in blds:
            if side < 0 and (a, b) == (24, 44):
                continue                   # replaced by three houses with porches (city.houses)
            if side < 0 and a < DRIVE[1] and b > DRIVE[0]:
                pieces = [(a, DRIVE[0] - 0.5), (DRIVE[1] + 0.5, b)]
            else:
                pieces = [(a, b)]
            for (pa, pb) in pieces:
                bl.box(((pa + pb) / 2, side * 19.0, SW + h / 2), (pb - pa, 10.0, h), M['wall_ext'])
                mesh = fac.setdefault(tex, Mesh())
                w = pb - pa
                if side > 0:
                    mesh.quad(((pa + pb) / 2, 13.99, SW + h / 2), (1, 0, 0), (0, 0, 1), w, h, (w / 6.0, h / 6.0))
                else:
                    mesh.quad(((pa + pb) / 2, -13.99, SW + h / 2), (-1, 0, 0), (0, 0, 1), w, h,
                              (w / 6.0, h / 6.0))
    for tex, mesh in sorted(fac.items()):
        bl.mesh(mesh.write('sw_' + tex), textured(tex + '.png', 0.9), shadows=False, name=tex)
    models.append(bl)
    city_zones = []          # registered after the original zones (footpath_north stays the default zone)
    city.shops(models, floors, W, lambda *a: city_zones.append(a), wall_marker, quad_visual)
    city.houses(models, floors, W, lambda *a: city_zones.append(a), wall_marker)
    lenses = city.signals(models)
    city.write_config(lenses, city.traffic(dyn))
    models.append(floors.model())

    # people: walking actors (no physics collision in gz-sim 8; visible to cameras and gpu_lidar)
    mv_skin = 'model://MaleVisitor/meshes/MaleVisitorWalk.dae'
    mp_walk = 'model://MaleVisitorPhone/meshes/MaleVisitorPhoneWalk.dae'
    mp_idle = 'model://MaleVisitorPhone/meshes/MaleVisitorPhoneIdle.dae'
    actors = ''
    mz = MALE_VISITOR_WALK_Z
    actors += actor_xml('ped_north_1', mv_skin, mv_skin,
                        walk_path([(-40, 7.2, SW + mz), (40, 7.2, SW + mz)], 1.2))
    actors += actor_xml('ped_north_2', mp_walk, mp_walk,
                        walk_path([(30, 7.6, SW), (-30, 7.6, SW)], 0.9))
    actors += actor_xml('ped_south_1', mv_skin, mv_skin,
                        walk_path([(35, -7.5, SW + mz), (-35, -7.5, SW + mz)], 1.1))
    # crossers walk on the pedestrian signal (city.signals, spec.signal_state): each loop is two signal
    # cycles; they leave the curb at the start of the walk phase and wait on footpath loops otherwise
    T = 2 * spec.SIGNAL_CYCLE
    def crossing(x, z):          # top of the north ramp -> road -> top of the south ramp
        rt = ROAD + RAMP_RUN
        return [(x, rt, SW + z), (x, ROAD, z), (x, -ROAD, z), (x, -rt, SW + z)]
    oa = spec.CROSSING_OFFSET['a']
    ca = crossing(0.5, mz)
    pts = (ca + [(0.5, -8.2, SW + mz), (11.0, -8.2, SW + mz), (0.5, -8.2, SW + mz)] + ca[::-1]
           + [(0.5, 8.0, SW + mz), (-9.5, 8.0, SW + mz), (0.5, 8.0, SW + mz), ca[0]])
    wps, _ = city.timed_walk(pts, {0: oa, 3: oa + 12.5, 7: oa + spec.SIGNAL_CYCLE,
                                   10: oa + spec.SIGNAL_CYCLE + 12.5}, T)
    actors += actor_xml('ped_cross_a', mv_skin, mv_skin, wps)
    ob = spec.CROSSING_OFFSET['b']
    cb = crossing(-25.5, 0.0)[::-1]           # starts on the south side
    pts = ([(-29.5, -8.2, SW), (-33.5, -8.2, SW), (-25.5, -8.2, SW)] + cb
           + [(-25.5, 8.2, SW), (-17.5, 8.2, SW), (-25.5, 8.2, SW)] + cb[::-1] + [(-25.5, -8.2, SW), (-29.5, -8.2, SW)])
    wps, _ = city.timed_walk(pts, {0: 0.0, 3: ob, 6: ob + 13.0, 10: ob + spec.SIGNAL_CYCLE,
                                   13: ob + spec.SIGNAL_CYCLE + 13.0}, T)
    actors += actor_xml('ped_cross_b', mp_walk, mp_walk, wps)
    actors += actor_xml('person_phone_bus_stop', mp_idle, mp_idle,
                        wps=[(0, (14.3, 8.3, SW, 0, 0, -PI / 2)), (10, (14.32, 8.3, SW, 0, 0, -PI / 2)),
                             (20, (14.3, 8.3, SW, 0, 0, -PI / 2))],
                        anim_name='idle', interp=False)
    statics = ''
    # standing people: in the bus shelter, and on the grass frontage beside the footpaths (clear of the walkers)
    for i, (x, y, yaw) in enumerate(((13.0, 8.4, -PI / 2), (-9.6, -9.5, PI / 2 + 0.4), (-33.5, 9.6, -PI / 2 + 0.3))):
        statics += ('<include><uri>model://FemaleVisitor</uri><name>person_standing_%d</name>'
                    '<pose>%s</pose></include>\n' % (i, pose_str((x, y, SW, 0, 0, yaw))))

    zone(W, 'footpath_north', -38.0, 6.9, SW + 0.02, 0.0, 'West end of the north footpath (2.7 m pavers), facing +x')
    zone(W, 'footpath_south', 38.0, -6.9, SW + 0.02, PI, 'East end of the south footpath, facing -x')
    zone(W, 'crosswalk_a_north', 0.0, 8.4, SW + 0.02, -PI / 2,
         'North end of crosswalk A (island cut-through), facing the 1:12 curb ramp')
    zone(W, 'crosswalk_b_south', -25.0, -8.4, SW + 0.02, PI / 2, 'South end of crosswalk B, facing the curb ramp')
    zone(W, 'bus_stop', 9.0, 7.0, SW + 0.02, 0.0, 'Footpath, 3 m west of the bus shelter, facing +x')
    zone(W, 'plaza_ramp', 15.0, 10.5, SW + 0.02, 0.0, '1:12 ramp with handrails up to a 0.6 m plaza, 1.8 m ahead')
    zone(W, 'driveway', 14.0, -2.0, 0.02, -PI / 2, 'On the road facing the driveway apron (7 deg) on the south side')
    zone(W, 'berm', -30.0, -8.0, SW + 0.02, PI, 'South footpath, facing -x; 11 deg grass berm on the left (x -40..-30)')
    zone(W, 'road', 40.0, 1.5, 0.02, PI, 'On the road, westbound lane (right-hand traffic), facing -x; '
                                         'scripted traffic stops behind a robot here')
    for a in city_zones:
        zone(*a)
    return W, models, dyn, lights, actors + statics
