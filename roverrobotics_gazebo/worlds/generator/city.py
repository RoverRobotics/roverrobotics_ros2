"""City features of rover_sidewalk: a row of shops with pickup points, houses with porches and doorstep drop
points, pedestrian and vehicle signals at both crosswalks, scripted traffic, and Rover Robotics branding.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package
(the Rover Robotics logo placed by logo.py is (c) Rover Robotics; see worlds/ATTRIBUTION.md).

Everything is static geometry except the traffic vehicles: free bodies with gravity off and no ground
contact, driven by gz VelocityControl. scripts/city_traffic.py (started by world.launch.py for this world)
runs the signal cycle and the vehicles from worlds/city_traffic.yaml, which this module writes.
"""

import math
import os

import numpy as np

import logo
import spec
from paths import OUT_WORLDS
from sdfgen import M, Mesh, Model, add_slope, box_inertia, color, f, surface, textured

PI = math.pi
SW = 0.15
ROAD = 5.0
RAMP_RUN = 1.8

# ----------------------------------------------------------------------------- shops (north, x -28..-12)
SHOP_X0, SHOP_W = -28.0, 4.0
SHOP_FRONT_Y = 13.88               # front face of the shopfront (the building facade is at 13.99)
SHOP_H = 3.3                       # shopfront height above the footpath
# (texture key, sign name, ArUco id, awning colour)
SHOPS = [('cafe', 'CORNER CAFE', 0, (0.55, 0.12, 0.10)),
         ('bakery', 'BAKERY', 1, (0.85, 0.62, 0.20)),
         ('rover', 'ROVER ROBOTICS', 2, (0.13, 0.14, 0.15)),
         ('pharmacy', 'PHARMACY', 9, (0.10, 0.45, 0.30))]

# ----------------------------------------------------------------------------- houses (south, x 24..44)
HOUSES = [(24.0, 30.5, 'facade_house_blue', (0.55, 0.12, 0.10), 'black'),
          (31.5, 38.5, 'facade_house_cream', (0.12, 0.25, 0.45), 'blue'),
          (39.5, 43.5, 'facade_house_sage', (0.20, 0.20, 0.22), 'green')]
HOUSE_H = 6.0
PORCH_D, PORCH_W, PATH_W = 1.6, 2.4, 1.2
PORCH_IDS = [13, 14, 15]
PARCEL_ID = 17

# ----------------------------------------------------------------------------- signals
SIGNAL_POLES = {   # crossing -> {end: (x, y)}; north pole faces the westbound approach, south the eastbound
    'a': {'n': (2.0, 5.75), 's': (-2.0, -5.75)},
    'b': {'n': (-23.0, 5.75), 's': (-27.0, -5.75)},
}
CROSSING_X = {'a': (-1.5, 1.5), 'b': (-26.5, -23.5)}
LIT = {'red': (1.0, 0.08, 0.04), 'amber': (1.0, 0.62, 0.0), 'green': (0.15, 1.0, 0.35)}
DIM = {'red': (0.22, 0.04, 0.03), 'amber': (0.22, 0.15, 0.02), 'green': (0.03, 0.18, 0.08)}

# ----------------------------------------------------------------------------- vehicles
# (name, lane, kind, colour, start x); lanes: west = north travel lane (y +LANE_Y, heading -x), east = south
VEHICLES = [('traffic_car_1', 'west', 'car', 'car_red', 20.0),
            ('traffic_van_1', 'west', 'van', 'car_white', -35.0),
            ('traffic_car_2', 'east', 'car', 'car_blue', -15.0),
            ('traffic_van_2', 'east', 'van', 'car_white', 35.0)]
CAR_L, CAR_W = 4.4, 1.8
VAN_L, VAN_W = 5.2, 1.9
BODY_Z0 = 0.1                      # collision starts 10 cm above the road: no ground contact (gravity off)


def lane_y(lane):
    return spec.LANE_Y if lane == 'west' else -spec.LANE_Y


def lens_mat(colour, lit):
    c = LIT[colour] if lit else DIM[colour]
    return color(c, spec=0.3, emissive=c if lit else (0, 0, 0))


# =============================================================================== shops

def shops(models, floors, W, zone, wall_marker, quad_visual):
    """Four shopfronts on the ground floor of the north building x -28..-12, each with a fascia sign, an
    awning and a pickup point: ArUco marker (with the logo) on the stall riser, a yellow delivery bay with
    a floor logo in front of it, and a spawn zone facing it."""
    sh = Model('city_shops')
    x0, x1 = SHOP_X0, SHOP_X0 + SHOP_W * len(SHOPS)
    yb = 13.985
    # one collision box for the whole shopfront row (the decorations are visual)
    sh.box(((x0 + x1) / 2, (SHOP_FRONT_Y + yb) / 2, SW + SHOP_H / 2), (x1 - x0, yb - SHOP_FRONT_Y, SHOP_H),
           M['trim'], visual=False)
    floors.add('pavers.png', x0, 9.0, x1, SHOP_FRONT_Y, SW + 0.003, 1.2)      # forecourt
    yf = SHOP_FRONT_Y - 0.003
    for k, (key, title, mid, awning) in enumerate(SHOPS):
        sx = x0 + SHOP_W * k
        xc = sx + SHOP_W / 2
        quad_visual(sh, 'model://rr_world_assets/meshes/unit_quad_x.obj',
                    textured('shops/shopfront_%s.png' % key, 0.5), (xc, yf, SW + SHOP_H / 2, 0, 0, -PI / 2),
                    SHOP_W, SHOP_H, name='shopfront_%s' % key)
        # fascia sign board (proud of the front), face texture on it
        sh.box((xc, SHOP_FRONT_Y - 0.04, SW + 3.0), (3.7, 0.06, 0.52), M['trim'], collide=False)
        if key == 'rover':
            logo.wall_face(sh, (xc, SHOP_FRONT_Y - 0.0725, SW + 3.0), -PI / 2, 3.6, 0.46, 'rr_logo_shop_sign.png',
                           name='rover_store_sign', emissive=(0.25, 0.25, 0.25))
            logo.wall_logo(sh, (sx + 1.4, yf - 0.004, SW + 1.62), -PI / 2, 1.5, 'horizontal_white',
                           name='rover_store_window_logo')
        else:
            quad_visual(sh, 'model://rr_world_assets/meshes/unit_quad_x.obj',
                        textured('shops/sign_%s.png' % key, 0.6), (xc, SHOP_FRONT_Y - 0.0725, SW + 3.0, 0, 0, -PI / 2),
                        3.6, 0.46, name='sign_%s' % key)
        # awning over the window and the door (visual; lowest edge 2.13 m above the forecourt)
        ang = math.atan2(0.32, 1.1)
        sh.box((xc, SHOP_FRONT_Y - 0.55, SW + 2.62 - 0.16), (3.6, 1.15, 0.03), color(awning), rpy=(ang, 0, 0),
               collide=False)
        sh.box((xc, SHOP_FRONT_Y - 1.1, SW + 2.22), (3.6, 0.02, 0.18), color(awning), collide=False)
        # pickup point: marker on the stall riser, PICKUP plate beside it, delivery bay on the forecourt
        mx = sx + 1.4
        wall_marker(sh, W, 'aruco_4x4_50', mid, 0.12, (mx, yf - 0.004, SW + 0.36), -PI / 2,
                    'Shop %d (%s) pickup point, stall riser below the window, centre 0.36 m, faces the street'
                    % (k + 1, title.title()))
        quad_visual(sh, 'model://rr_world_assets/meshes/unit_quad_x.obj',
                    textured('signs/sign_pickup_%d.png' % mid, 0.6), (sx + 2.15, yf - 0.002, SW + 0.36, 0, 0, -PI / 2),
                    0.4, 0.2, name='pickup_plate_%d' % mid)
        bx0, bx1, by0, by1 = mx - 0.7, mx + 0.7, SHOP_FRONT_Y - 1.1, SHOP_FRONT_Y - 0.02
        for (a, b, c, d) in ((bx0, by0, bx1, by0 + 0.06), (bx0, by1 - 0.06, bx1, by1),
                             (bx0, by0, bx0 + 0.06, by1), (bx1 - 0.06, by0, bx1, by1)):
            floors.add('yellow', a, b, c, d, SW + 0.005)
        logo.floor_logo(sh, (mx, (by0 + by1) / 2, SW + 0.0055), 0.0, 0.9, name='bay_logo_%d' % mid)
        zone(W, 'shop_%d' % (k + 1), mx, 12.0, SW + 0.02, PI / 2,
             'Forecourt facing shop %d (%s): pickup point (ArUco %d on the stall riser) 1.9 m ahead, yellow '
             'delivery bay from 0.8 m' % (k + 1, title.title(), mid))
    models.append(sh)


# =============================================================================== houses + porches

def houses(models, floors, W, zone, wall_marker):
    """Three houses on the south side (x 24..44) with porches: 1:12 ramp to a 0.15 m porch, a single 10 cm
    step, and three 17 cm steps with handrails. Each has a mailbox at the footpath, a doormat with the
    logo and an ArUco marker on the door (doorstep drop point); the stairs porch has a parcel box at the
    foot of the steps for robots that cannot climb them."""
    hs = Model('city_houses')
    roofs = Mesh()
    fac = {}
    yf = -13.99                       # facade plane (faces +y, the street)
    for i, ((a, b, tex, door_rgb, mbox), (xc, kind, h)) in enumerate(zip(HOUSES, spec.PORCHES)):
        w = b - a
        hs.box(((a + b) / 2, -19.0, SW + HOUSE_H / 2), (w, 10.0, HOUSE_H), M['wall_ext'])
        m = fac.setdefault(tex, Mesh())
        m.quad(((a + b) / 2, yf, SW + HOUSE_H / 2), (-1, 0, 0), (0, 0, 1), w, HOUSE_H)
        # gable roof (visual): ridge along x
        z0, z1 = SW + HOUSE_H, SW + HOUSE_H + 2.2
        p = [(a - 0.2, -13.7, z0), (b + 0.2, -13.7, z0), (b + 0.2, -19.0, z1), (a - 0.2, -19.0, z1)]
        q = [(b + 0.2, -24.3, z0), (a - 0.2, -24.3, z0), (a - 0.2, -19.0, z1), (b + 0.2, -19.0, z1)]
        roofs._add(p, [(0, 0)] * 4, (0, 0.38, 0.92))
        roofs._add(q, [(0, 0)] * 4, (0, -0.38, 0.92))
        roofs._add([(a, -14.0, z0), (a, -19.0, z1), (a, -24.0, z0)], [(0, 0)] * 3, (-1, 0, 0))
        roofs._add([(b, -24.0, z0), (b, -19.0, z1), (b, -14.0, z0)], [(0, 0)] * 3, (1, 0, 0))

        top = SW + h
        yd0, yd1 = yf, yf + PORCH_D                    # porch deck y range (-13.99 .. -12.39)
        hs.box((xc, (yd0 + yd1) / 2, SW + h / 2), (PORCH_W, PORCH_D, h), M['wood_light'], surf=surface(0.9))
        y_path = yd1
        if kind == 'ramp':
            run = add_slope(hs, (xc, yd1 + h * spec.PORCH_RAMP, SW), -PI / 2, math.atan(1.0 / spec.PORCH_RAMP), h,
                            PATH_W, M['concrete'], surf=surface(0.9))
            y_path = yd1 + run
        elif kind == 'stairs':
            n = int(round(h / spec.STAIR_RISE))
            for j in range(1, n):
                hj = (n - j) * spec.STAIR_RISE
                ya = yd1 + (j - 1) * spec.STAIR_RUN
                hs.box((xc, ya + spec.STAIR_RUN / 2, SW + hj / 2), (PATH_W, spec.STAIR_RUN, hj), M['stair'])
            y_path = yd1 + (n - 1) * spec.STAIR_RUN
            for sgn in (1, -1):
                xr = xc + sgn * (PATH_W / 2 + 0.05)
                pa, pb = (xr, y_path, SW + spec.STAIR_RISE + 0.9), (xr, yd1 - 0.05, top + 0.9)
                hs.cyl_between(pa, pb, 0.022, M['rail'])
                hs.cyl_between((xr, y_path, SW), pa, 0.025, M['rail'])
                # deck rails: along the side and the front either side of the stairs
                xs = xc + sgn * (PORCH_W / 2 - 0.05)
                hs.cyl_between((xs, yd0 + 0.05, top + 0.9), (xs, yd1 - 0.05, top + 0.9), 0.022, M['rail'])
                hs.cyl_between((xs, yd1 - 0.05, top + 0.9), pb, 0.022, M['rail'])
                hs.cyl_between((xs, yd0 + 0.05, top), (xs, yd0 + 0.05, top + 0.9), 0.025, M['rail'])
        # porch posts (collide) and roof (visual)
        for sgn in (1, -1):
            hs.cyl((xc + sgn * (PORCH_W / 2 - 0.08), yd1 - 0.1, top + 1.3), 0.06, 2.6, M['white'])
        hs.box((xc, (yd0 + yd1) / 2 + 0.05, top + 2.64), (PORCH_W + 0.2, PORCH_D + 0.15, 0.08), M['trim'], collide=False)
        # door (visual on the facade), knob, doormat with a white logo
        hs.box((xc, yf + 0.02, top + 1.05), (1.0, 0.04, 2.1), color(door_rgb, spec=0.3), collide=False)
        hs.box((xc, yf + 0.005, top + 1.1), (1.16, 0.01, 2.22), M['white'], collide=False)
        hs.sph((xc + 0.38, yf + 0.06, top + 1.0), 0.03, M['copper'], collide=False)
        hs.box((xc, yf + 0.4, top + 0.006), (0.9, 0.55, 0.012), color((0.22, 0.16, 0.11)), collide=False)
        logo.floor_logo(hs, (xc, yf + 0.4, top + 0.0125), PI, 0.7, 'horizontal_white', name='doormat_logo_%d' % (i + 1))
        mid = PORCH_IDS[i]
        what = {'ramp': '1:12 ramp up to a %g m porch' % h, 'step': 'single %g cm step up to the porch' % (h * 100),
                'stairs': '%d steps of %g cm (handrails) up to a %g m porch'
                          % (int(round(h / spec.STAIR_RISE)), spec.STAIR_RISE * 100, h)}[kind]
        wall_marker(hs, W, 'aruco_4x4_50', mid, 0.12, (xc, yf + 0.042, top + 0.36), PI / 2,
                    'House %d front door (doorstep drop point, %s), centre 0.36 m above the porch floor'
                    % (i + 1, what))
        # front path, mailbox at the footpath (post collides)
        floors.add('pavers.png', xc - PATH_W / 2, y_path, xc + PATH_W / 2, -9.0, SW + 0.003, 1.2)
        mx = xc - 1.0
        hs.cyl((mx, -9.35, SW + 0.5), 0.04, 1.0, M['pole'])
        hs.box((mx, -9.35, SW + 1.08), (0.2, 0.46, 0.2), M[mbox] if mbox in M else M['black'], collide=False)
        hs.cyl((mx, -9.35, SW + 1.18), 0.1, 0.46, M[mbox] if mbox in M else M['black'], rpy=(PI / 2, 0, 0),
               collide=False)
        hs.box((mx + 0.11, -9.45, SW + 1.22), (0.01, 0.04, 0.16), M['red'], collide=False)
        zone(W, 'porch_%d' % (i + 1), xc, -7.8, SW + 0.02, -PI / 2,
             'South footpath at house %d, facing its front path: %s; door (ArUco %d, doorstep drop point) %.1f m ahead'
             % (i + 1, what, mid, -7.8 - yf))
        if kind != 'stairs':
            zone(W, 'doorstep_%d' % (i + 1), xc, yf + 1.05, top + 0.02, -PI / 2,
                 'On the porch of house %d (%g m), facing the door: ArUco %d %.1f m ahead, doormat drop point'
                 % (i + 1, h, mid, 1.05 - 0.04))
        else:
            # parcel box at the foot of the steps (drop point for robots that cannot climb them)
            px, py = xc + 0.95, y_path + 0.2
            hs.box((px, py, SW + 0.21), (0.45, 0.4, 0.42), M['bin_green'])
            hs.box((px, py, SW + 0.425), (0.47, 0.42, 0.01), M['trim'], collide=False)
            wall_marker(hs, W, 'aruco_4x4_50', PARCEL_ID, 0.10, (px, py + 0.202, SW + 0.27), PI / 2,
                        'House %d parcel box at the foot of the porch steps, street side, centre 0.27 m' % (i + 1))
            zone(W, 'porch_%d_parcel' % (i + 1), px, py + 1.7, SW + 0.02, -PI / 2,
                 'Front yard of house %d facing the parcel box (ArUco %d) 1.5 m ahead, beside the porch steps'
                 % (i + 1, PARCEL_ID))
    for tex, mesh in sorted(fac.items()):
        hs.mesh(mesh.write('sw_' + tex), textured(tex + '.png', 0.9), shadows=False, name=tex)
    hs.mesh(roofs.write('sw_house_roofs', uv=False), color((0.30, 0.22, 0.20)), name='roofs')
    models.append(hs)


def porch_path_cuts():
    """x ranges of the house front paths (no grass strip there)."""
    return [(xc - PATH_W / 2, xc + PATH_W / 2) for (xc, _, _) in spec.PORCHES]


# =============================================================================== signals

def signals(models):
    """Pedestrian heads (red over green, facing across the road) and vehicle heads (red / amber / green,
    facing the approaching lane) on one pole at each end of both crossings. Returns the lens visuals."""
    sg = Model('city_signals')
    lenses = {}
    for c in sorted(SIGNAL_POLES):
        ped0, veh0 = spec.signal_state(0.0, c)
        for end, (px, py) in sorted(SIGNAL_POLES[c].items()):
            side = 1 if end == 'n' else -1
            sg.cyl((px, py, SW + 1.8), 0.07, 3.6, M['pole'])
            sg.cyl((px, py, SW + 3.62), 0.09, 0.04, M['pole'], collide=False)
            # pedestrian head, faces across the road (-y for the north pole)
            hx, hy, hz = px, py - side * 0.2, SW + 2.6
            sg.box((hx, hy, hz), (0.34, 0.2, 0.62), M['black'], collide=False)
            sg.box((hx, py - side * 0.08, hz), (0.06, 0.06, 0.1), M['pole'], collide=False)
            for col, dz in (('red', 0.145), ('green', -0.145)):
                nm = 'x%s_%s_ped_%s' % (c, end, col)
                sg.box((hx, hy - side * 0.106, hz + dz), (0.22, 0.012, 0.22), lens_mat(col, col == ped0),
                       collide=False, name=nm)
                sg.box((hx, hy - side * 0.16, hz + dz + 0.115), (0.24, 0.1, 0.012), M['black'], collide=False)  # hood
                lenses.setdefault(c, {})[nm + '_v'] = ('ped', col)
            # vehicle head, faces the approaching traffic (+x for the north pole: westbound cars)
            vx, vz = px + side * 0.2, SW + 3.15
            sg.box((vx, py, vz), (0.2, 0.34, 0.95), M['black'], collide=False)
            sg.box((px + side * 0.08, py, vz), (0.06, 0.06, 0.1), M['pole'], collide=False)
            for col, dz in (('red', 0.3), ('amber', 0.0), ('green', -0.3)):
                nm = 'x%s_%s_veh_%s' % (c, end, col)
                sg.cyl((vx + side * 0.106, py, vz + dz), 0.1, 0.012, lens_mat(col, col == veh0), rpy=(0, PI / 2, 0),
                       collide=False, name=nm)
                sg.box((vx + side * 0.15, py, vz + dz + 0.11), (0.1, 0.24, 0.012), M['black'], collide=False)
                lenses[c][nm + '_v'] = ('veh', col)
    models.append(sg)
    return lenses


# =============================================================================== traffic

def vehicle(name, kind, mat, x, y, yaw, branded):
    m = Model(name, (x, y, 0, 0, 0, yaw), static=False)
    m.items.append('<gravity>false</gravity>')
    if kind == 'car':
        L, Wd = CAR_L, CAR_W
        m.box((0, 0, 0.675), (L, Wd, 0.75), M[mat], collide=False)
        m.box((0, 0, (BODY_Z0 + 1.05) / 2), (L, Wd, 1.05 - BODY_Z0), visual=False, name='body')
        m.box((-0.2, 0, 1.325), (2.4, 1.6, 0.55), M['car_glass'], name='cabin')
        m.box((-0.2, 0, 1.61), (2.3, 1.55, 0.03), M[mat], collide=False)
        wheels = (-1.4, 1.4)
        if branded:
            for sgn in (1, -1):
                logo.wall_logo(m, (0.35, sgn * (Wd / 2 + 0.004), 0.72), sgn * PI / 2, 0.9, 'horizontal',
                               name='door_logo_%s' % ('l' if sgn > 0 else 'r'))
        mass, size = 1400.0, (L, Wd, 1.5)
    else:
        L, Wd = VAN_L, VAN_W
        m.box((-0.45, 0, 1.3), (L - 0.9, Wd, 1.9), M[mat], collide=False)          # cargo box
        m.box((L / 2 - 0.45, 0, 0.95), (0.9, Wd, 1.2), M[mat], collide=False)        # cab
        m.box((L / 2 - 0.5, 0, 1.75), (0.8, Wd - 0.1, 0.55), M['car_glass'], collide=False)
        m.box((L / 2 - 0.45, 0, 2.14), (0.9, Wd, 0.22), M[mat], collide=False)       # cab roof
        m.box((0, 0, (BODY_Z0 + 2.25) / 2), (L, Wd, 2.25 - BODY_Z0), visual=False, name='body')
        wheels = (-1.75, 1.75)
        for sgn in (1, -1):
            logo.wall_logo(m, (-0.45, sgn * (Wd / 2 + 0.004), 1.45), sgn * PI / 2, 2.8, 'horizontal',
                           name='side_logo_%s' % ('l' if sgn > 0 else 'r'))
        logo.wall_logo(m, (-L / 2 - 0.004, 0, 1.5), PI, 1.4, 'horizontal', name='rear_logo')
        mass, size = 2200.0, (L, Wd, 2.2)
    for wx in wheels:
        for wy in (-(Wd / 2 - 0.1), Wd / 2 - 0.1):
            m.cyl((wx, wy, 0.32), 0.32, 0.22, M['tyre'], rpy=(PI / 2, 0, 0), collide=False)
    for wy in (-0.6, 0.6):
        m.box((L / 2, wy, 0.8), (0.02, 0.25, 0.1), M['lamp'], collide=False)
        m.box((-L / 2, wy, 0.85), (0.02, 0.22, 0.1), M['red'], collide=False)
    m.set_inertial(mass, *box_inertia(mass, *size), com=(0, 0, 0.8))
    m.extra = ('<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">'
               '<topic>/model/%s/cmd_vel</topic></plugin>' % name)
    return m, L, Wd


def traffic(dyn):
    out = []
    for name, lane, kind, mat, x in VEHICLES:
        yaw = PI if lane == 'west' else 0.0
        m, L, Wd = vehicle(name, kind, mat, x, lane_y(lane), yaw, branded=(name == 'traffic_car_2'))
        dyn.append(m)
        out.append((name, lane, kind, L, Wd))
    return out


# =============================================================================== branding

def banners(fu, poles):
    """Two-sided vertical logo banners on street-light poles (visual, 3.0-4.3 m), plane across the road so
    traffic and robots along the street see them face on."""
    for (x, side) in poles:
        y0 = side * 5.7
        yc = y0 + side * 0.42
        zc = SW + 3.65
        fu.box((x, yc, zc), (0.02, 0.6, 1.25), M['white'], collide=False)
        for zz in (zc + 0.64, zc - 0.64):
            fu.cyl_between((x, y0, zz), (x, y0 + side * 0.74, zz), 0.012, M['pole'], collide=False)
        for sgn in (1, -1):
            logo.wall_logo(fu, (x + sgn * 0.0105, yc, zc + 0.08), 0.0 if sgn > 0 else PI, 0.5, 'vertical',
                           name='banner_%g_%d_%s' % (x, side, 'e' if sgn > 0 else 'w'))


def branding(brand):
    """Bus shelter fascia and a wall sign on the south grey building (the north brick building has one)."""
    logo.panel(brand, (13.5, 7.74, SW + 2.33), -PI / 2, (0.03, 2.9, 0.3), name='shelter_fascia')
    logo.wall_logo(brand, (13.5, 7.7235, SW + 2.33), -PI / 2, 0.66, 'horizontal_white', name='shelter_fascia_logo')
    logo.panel(brand, (-1.0, -13.955, SW + 8.6), PI / 2, (0.05, 4.6, 1.8), name='south_facade_logo_panel')
    logo.wall_logo(brand, (-1.0, -13.928, SW + 8.6), PI / 2, 4.0, 'horizontal_white', name='south_facade_logo')


# =============================================================================== synchronized crossers

def timed_walk(pts, anchors, period, turn=1.0):
    """Waypoints for a looping walk whose departures from some vertices are fixed in time (so pedestrians
    cross on the walk signal). pts: closed loop [(x, y, z), ...] with pts[-1] == pts[0]; anchors:
    {vertex index: departure time}, must include 0 (time 0); the loop takes `period`. At a vertex where
    the heading changes the walker turns for `turn` s while shuffling 5 cm. Returns (waypoints, speeds)."""
    P = [np.array(p, float) for p in pts]
    n = len(P) - 1
    head = [math.atan2(*(P[k + 1][:2] - P[k][:2])[::-1]) for k in range(n)]
    def dwell(k):
        a, b = head[(k - 1) % n], head[k % n]
        return turn if abs(((b - a) + PI) % (2 * PI) - PI) > 0.05 else 0.0
    anchors = dict(anchors)
    anchors[n] = period
    keys = sorted(anchors)
    dep = {0: anchors[0]}
    arr = {}
    speeds = []
    for i, j in zip(keys[:-1], keys[1:]):
        dist = sum(float(np.linalg.norm(P[k + 1][:2] - P[k][:2])) for k in range(i, j))
        dw = sum(dwell(k) for k in range(i + 1, j + 1))
        v = dist / (anchors[j] - anchors[i] - dw)
        speeds.append(v)
        t = anchors[i]
        for k in range(i, j):
            t += float(np.linalg.norm(P[k + 1][:2] - P[k][:2])) / v
            arr[k + 1] = t
            t += dwell(k + 1)
            dep[k + 1] = t
    wps = []
    def shifted(k):
        u = P[(k + 1) % n if k < n else 1][:2] - P[k % n][:2]
        u = u / np.linalg.norm(u)
        q = P[k].copy()
        q[:2] += 0.05 * u
        return q
    q0 = shifted(0) if dwell(0) else P[0]
    wps.append((0.0, tuple(q0) + (0, 0, head[0])))
    for k in range(1, n + 1):
        yaw_in = head[k - 1]
        start = P[k] if not dwell(k) else P[k]
        wps.append((arr[k], tuple(start) + (0, 0, yaw_in)))
        if dwell(k):
            wps.append((dep[k], tuple(shifted(k)) + (0, 0, head[k % n])))
    return wps, speeds


# =============================================================================== config for the traffic node

def write_config(lenses, vehicles):
    """worlds/city_traffic.yaml: everything scripts/city_traffic.py needs (generated, do not edit)."""
    def g(v):
        return f(v)
    lines = ['# Signals and traffic of rover_sidewalk, for scripts/city_traffic.py (generated by',
             '# worlds/generator/city.py from spec.py; edit the generator, not this file).',
             'world: rover_sidewalk',
             'signals:',
             '  cycle: %s' % g(spec.SIGNAL_CYCLE),
             '  ped_walk: %s' % g(spec.PED_WALK),
             '  veh_green: [%s, %s]' % (g(spec.VEH_GREEN[0]), g(spec.VEH_GREEN[1])),
             '  veh_amber: %s' % g(spec.VEH_AMBER),
             '  lit: {%s}' % ', '.join('%s: [%s]' % (k, ', '.join(g(v) for v in LIT[k])) for k in sorted(LIT)),
             '  dim: {%s}' % ', '.join('%s: [%s]' % (k, ', '.join(g(v) for v in DIM[k])) for k in sorted(DIM)),
             'crossings:']
    for c in sorted(CROSSING_X):
        x0, x1 = CROSSING_X[c]
        # stop lines (vehicle front): the white stop bar is 0.3-0.6 m outside the crossing
        lines.append('  %s: {offset: %s, x0: %s, x1: %s, stop_west: %s, stop_east: %s}'
                     % (c, g(spec.CROSSING_OFFSET[c]), g(x0), g(x1), g(x1 + 0.9), g(x0 - 0.9)))
        lines.append('  %s_lenses:' % c)
        for nm, (kind, col) in sorted(lenses[c].items()):
            lines.append('    city_signals::link::%s: [%s, %s]' % (nm, kind, col))
    lines += ['lanes:',
              '  west: {y: %s, dir: -1}' % g(spec.LANE_Y),
              '  east: {y: %s, dir: 1}' % g(-spec.LANE_Y),
              'traffic:',
              '  road_end: %s' % g(spec.ROAD_END),
              '  road_half_width: %s' % g(ROAD),
              '  speed: %s' % g(spec.CAR_SPEED),
              '  accel: %s' % g(spec.CAR_ACCEL),
              '  decel: %s' % g(spec.CAR_DECEL),
              '  vehicles:']
    for name, lane, kind, L, Wd in vehicles:
        lines.append('    - {name: %s, lane: %s, kind: %s, length: %s, width: %s}' % (name, lane, kind, g(L), g(Wd)))
    os.makedirs(OUT_WORLDS, exist_ok=True)
    path = os.path.join(OUT_WORLDS, 'city_traffic.yaml')
    with open(path, 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    return path
