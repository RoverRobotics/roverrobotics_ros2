"""Small helpers to write SDF worlds from primitives and generated OBJ meshes.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.
"""

import math
import os

import numpy as np

from paths import OUT_PKG

ASSET_MODEL = 'rr_world_assets'
MESH_DIR = os.path.join(OUT_PKG, 'models', ASSET_MODEL, 'meshes')
TEX_URI = 'model://%s/materials/textures/' % ASSET_MODEL
MARKER_URI = 'model://rr_markers/materials/textures/'


def f(v):
    return ('%.4f' % v).rstrip('0').rstrip('.') if abs(v) > 5e-5 else '0'


def pose_str(p):
    p = list(p) + [0.0] * (6 - len(p))
    return ' '.join(f(v) for v in p)


def rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rpy_of(m):
    pitch = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(m[2, 1], m[2, 2])
        yaw = math.atan2(m[1, 0], m[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-m[0, 1], m[1, 1])
    return roll, pitch, yaw


# ----------------------------------------------------------------------------- materials

def color(rgb, spec=0.15, emissive=None, alpha=1.0):
    r, g, b = rgb
    s = ('<material><ambient>%s %s %s %s</ambient><diffuse>%s %s %s %s</diffuse>'
         '<specular>%s %s %s 1</specular>' % (f(r), f(g), f(b), f(alpha), f(r), f(g), f(b),
                                             f(alpha), f(spec), f(spec), f(spec)))
    if emissive:
        s += '<emissive>%s %s %s 1</emissive>' % tuple(f(v) for v in emissive)
    return s + '</material>'


def textured(tex, rough=0.85, metal=0.0, tint=(1, 1, 1), uri=None):
    t = '%s %s %s 1' % tuple(f(v) for v in tint)
    return ('<material><ambient>%s</ambient><diffuse>%s</diffuse><specular>0.1 0.1 0.1 1</specular>'
            '<pbr><metal><albedo_map>%s</albedo_map><roughness>%s</roughness>'
            '<metalness>%s</metalness></metal></pbr></material>'
            % (t, t, (uri or TEX_URI) + tex, f(rough), f(metal)))


def glossy(rgb, rough=0.08, metal=0.0):
    r, g, b = rgb
    return ('<material><ambient>%s %s %s 1</ambient><diffuse>%s %s %s 1</diffuse>'
            '<specular>0.9 0.9 0.9 1</specular><pbr><metal><roughness>%s</roughness>'
            '<metalness>%s</metalness></metal></pbr></material>'
            % (f(r), f(g), f(b), f(r), f(g), f(b), f(rough), f(metal)))


M = {
    'concrete': color((0.62, 0.61, 0.58)),
    'concrete_dark': color((0.45, 0.45, 0.44)),
    'ramp': color((0.58, 0.52, 0.44)),
    'step': color((0.50, 0.52, 0.60)),
    'stair': color((0.66, 0.64, 0.60)),
    'curb': color((0.70, 0.70, 0.68)),
    'deck': color((0.48, 0.40, 0.33)),
    'wall': color((0.88, 0.87, 0.83)),
    'wall_ext': color((0.78, 0.74, 0.66)),
    'wall_whs': color((0.62, 0.65, 0.68)),
    'trim': color((0.30, 0.30, 0.32)),
    'rail': color((0.75, 0.75, 0.78), spec=0.6),
    'yellow': color((0.95, 0.78, 0.08)),
    'white': color((0.95, 0.95, 0.95)),
    'black': color((0.05, 0.05, 0.05)),
    'red': color((0.80, 0.10, 0.10)),
    'green': color((0.10, 0.60, 0.15)),
    'blue': color((0.10, 0.25, 0.80)),
    'orange': color((0.95, 0.45, 0.05)),
    'cardboard': color((0.70, 0.55, 0.35)),
    'pallet': color((0.62, 0.48, 0.30)),
    'rack_blue': color((0.10, 0.25, 0.60), spec=0.4),
    'rack_orange': color((0.95, 0.42, 0.05), spec=0.4),
    'wood_furn': color((0.55, 0.38, 0.22)),
    'wood_light': color((0.78, 0.65, 0.48)),
    'counter_top': glossy((0.25, 0.25, 0.27), 0.25),
    'cabinet': color((0.92, 0.92, 0.90)),
    'steel': glossy((0.75, 0.76, 0.78), 0.3, 0.8),
    'fabric': color((0.30, 0.38, 0.50)),
    'fabric2': color((0.55, 0.45, 0.35)),
    'screen': glossy((0.02, 0.02, 0.03), 0.1),
    'copper': glossy((0.85, 0.50, 0.25), 0.3, 0.9),
    'glass': color((0.6, 0.75, 0.85), spec=0.8, alpha=0.35),
    'bottle': color((0.15, 0.45, 0.25), spec=0.6),   # opaque dark-green bottle (kitchen counter)
    'rock': color((0.48, 0.46, 0.43)),
    'gravel': color((0.55, 0.53, 0.50)),
    'rubber': color((0.08, 0.08, 0.08)),
    'grass_dark': color((0.20, 0.36, 0.12)),
    'leaf': color((0.15, 0.42, 0.15)),
    'car_red': glossy((0.60, 0.08, 0.06), 0.3, 0.5),
    'car_blue': glossy((0.10, 0.18, 0.45), 0.3, 0.5),
    'car_white': glossy((0.85, 0.85, 0.85), 0.3, 0.5),
    'car_grey': glossy((0.35, 0.36, 0.38), 0.3, 0.5),
    'car_glass': glossy((0.08, 0.10, 0.12), 0.05),
    'tyre': color((0.06, 0.06, 0.06)),
    'pole': color((0.25, 0.27, 0.28), spec=0.4),
    'bench_wood': color((0.50, 0.33, 0.18)),
    'bin_green': color((0.12, 0.35, 0.20)),
    'lamp': color((1.0, 0.95, 0.80), emissive=(1.0, 0.95, 0.8)),
    'pad': color((0.30, 0.31, 0.33)),
    'ice': glossy((0.80, 0.88, 0.95), 0.05),
    'wet': glossy((0.25, 0.27, 0.30), 0.05),
    # farm
    'lettuce': color((0.33, 0.62, 0.18)),
    'lettuce_in': color((0.58, 0.82, 0.32)),
    'corn_leaf': color((0.24, 0.48, 0.13)),
    'corn_stalk': color((0.42, 0.55, 0.22)),
    'tassel': color((0.82, 0.72, 0.42)),
    'trunk': color((0.33, 0.24, 0.16)),
    'canopy': color((0.14, 0.36, 0.11)),
    'canopy2': color((0.20, 0.44, 0.14)),
    'apple_red': glossy((0.78, 0.06, 0.05), 0.35),
    'apple_green': glossy((0.62, 0.85, 0.15), 0.35),
    'strawberry': glossy((0.88, 0.04, 0.08), 0.3),
    'straw_leaf': color((0.18, 0.48, 0.14)),
    'grape': glossy((0.32, 0.08, 0.38), 0.3),
    'vine_leaf': color((0.26, 0.47, 0.12)),
    'stem': color((0.30, 0.38, 0.12)),
    'post_wood': color((0.50, 0.40, 0.28)),
    'crate_blue': color((0.12, 0.35, 0.72)),
}


def surface(mu=None, mu2=None, kp=None):
    s = '<surface>'
    if mu is not None:
        s += '<friction><ode><mu>%s</mu><mu2>%s</mu2></ode></friction>' % (
            f(mu), f(mu2 if mu2 is not None else mu))
    if kp is not None:
        s += '<contact><ode><kp>%s</kp></ode></contact>' % f(kp)
    return s + '</surface>'


# ----------------------------------------------------------------------------- meshes

class Mesh:
    """Triangle soup with UVs and normals, written as OBJ (no material file)."""

    def __init__(self):
        self.v, self.vt, self.vn, self.faces = [], [], [], []

    def _add(self, pts, uvs, normal):
        i0 = len(self.v)
        self.v.extend(pts)
        self.vt.extend(uvs)
        self.vn.append(normal)
        n = len(self.vn)
        k = len(pts)
        for j in range(1, k - 1):
            self.faces.append(((i0 + 1, i0 + 1, n), (i0 + j + 1, i0 + j + 1, n),
                               (i0 + j + 2, i0 + j + 2, n)))

    def quad(self, c, ax_u, ax_v, w, h, uv=(1.0, 1.0)):
        """Quad centred at c spanned by unit vectors ax_u (width) and ax_v (height).
        Normal = ax_u x ax_v. The image is upright and unmirrored when viewed from the normal side."""
        c, au, av = np.array(c, float), np.array(ax_u, float), np.array(ax_v, float)
        nrm = np.cross(au, av)
        p = [c - au * w / 2 - av * h / 2, c + au * w / 2 - av * h / 2,
             c + au * w / 2 + av * h / 2, c - au * w / 2 + av * h / 2]
        uvs = [(0, 0), (uv[0], 0), (uv[0], uv[1]), (0, uv[1])]
        self._add([tuple(x) for x in p], uvs, tuple(nrm))

    def box(self, c, size, rpy=(0, 0, 0), tile=None):
        r = rot(rpy)
        c = np.array(c, float)
        sx, sy, sz = size
        ex, ey, ez = r[:, 0], r[:, 1], r[:, 2]
        def uvs(a, b):
            return (a / tile, b / tile) if tile else (1.0, 1.0)
        self.quad(c + ez * sz / 2, ex, ey, sx, sy, uvs(sx, sy))
        self.quad(c - ez * sz / 2, ey, ex, sy, sx, uvs(sy, sx))
        self.quad(c + ex * sx / 2, ey, ez, sy, sz, uvs(sy, sz))
        self.quad(c - ex * sx / 2, -ey, ez, sy, sz, uvs(sy, sz))
        self.quad(c + ey * sy / 2, -ex, ez, sx, sz, uvs(sx, sz))
        self.quad(c - ey * sy / 2, ex, ez, sx, sz, uvs(sx, sz))

    def sphere(self, c, r, scale=(1, 1, 1), rpy=(0, 0, 0), seg=8, rings=5):
        c = np.array(c, float)
        m = rot(rpy) @ np.diag(scale)
        def pt(i, j):
            th = math.pi * i / rings
            ph = 2 * math.pi * j / seg
            local = np.array([math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph),
                              math.cos(th)]) * r
            return c + m @ local
        for i in range(rings):
            for j in range(seg):
                a, b, cc, d = pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1)
                n = np.cross(b - a, d - a) if i == 0 else np.cross(b - a, cc - a)
                if np.linalg.norm(n) < 1e-12:
                    n = np.cross(cc - b, d - b)
                n = n / (np.linalg.norm(n) + 1e-12)
                if np.dot(n, (a + cc) / 2 - c) < 0:
                    n = -n
                pts = [a, b, cc, d] if i not in (0, rings - 1) else ([a, b, cc] if i == 0 else [a, b, d])
                if np.dot(np.cross(pts[1] - pts[0], pts[2] - pts[0]), n) < 0:
                    pts = pts[::-1]
                self._add([tuple(x) for x in pts], [(0, 0)] * len(pts), tuple(n))

    def cylinder(self, c, r, length, rpy=(0, 0, 0), seg=12):
        c = np.array(c, float)
        m = rot(rpy)
        ring = [np.array([r * math.cos(2 * math.pi * k / seg), r * math.sin(2 * math.pi * k / seg)])
                for k in range(seg)]
        for k in range(seg):
            a, b = ring[k], ring[(k + 1) % seg]
            pts = [c + m @ np.array([a[0], a[1], -length / 2]), c + m @ np.array([b[0], b[1], -length / 2]),
                   c + m @ np.array([b[0], b[1], length / 2]), c + m @ np.array([a[0], a[1], length / 2])]
            mid = (a + b) / 2
            n = m @ np.array([mid[0], mid[1], 0.0])
            self._add([tuple(x) for x in pts], [(0, 0)] * 4, tuple(n / np.linalg.norm(n)))
        for sgn in (1, -1):
            pts = [c + m @ np.array([p[0], p[1], sgn * length / 2]) for p in ring]
            if sgn < 0:
                pts = pts[::-1]
            self._add([tuple(x) for x in pts], [(0, 0)] * seg, tuple(m @ np.array([0, 0, sgn])))

    def empty(self):
        return not self.faces

    def write(self, name, uv=True):
        """uv=False: no texture coordinates (untextured parts; about a third smaller file)."""
        os.makedirs(MESH_DIR, exist_ok=True)
        path = os.path.join(MESH_DIR, name + '.obj')
        mtl = os.path.join(MESH_DIR, 'rr_default.mtl')
        if not os.path.exists(mtl):
            with open(mtl, 'w') as fh:
                fh.write('# placeholder material; the SDF <material> of each visual applies\n'
                         'newmtl rr_default\nKa 1 1 1\nKd 0.8 0.8 0.8\nKs 0 0 0\nd 1\nillum 1\n')
        with open(path, 'w') as fh:
            fh.write('# generated by worlds/generator\nmtllib rr_default.mtl\nusemtl rr_default\n')
            for x in self.v:
                fh.write('v %.3f %.3f %.3f\n' % x)
            for x in (self.vt if uv else ()):
                fh.write('vt %.4f %.4f\n' % x)
            for x in self.vn:
                fh.write('vn %.3f %.3f %.3f\n' % x)
            fmt = '%d/%d/%d' if uv else '%d//%d'
            for face in self.faces:
                fh.write('f ' + ' '.join(fmt % (t if uv else (t[0], t[2])) for t in face) + '\n')
        return 'model://%s/meshes/%s.obj' % (ASSET_MODEL, name)


# ----------------------------------------------------------------------------- SDF model

class Model:
    def __init__(self, name, pose=(0, 0, 0), static=True):
        self.name, self.pose, self.static = name, pose, static
        self.items = []
        self.inertial = None
        self.extra = ''
        self.n = 0

    def _name(self, kind, name):
        self.n += 1
        return name or '%s_%d' % (kind, self.n)

    def _geom(self, kind, pose, geom, mat=None, collide=True, visual=True, surf='', name=None,
              shadows=True):
        nm = self._name(kind, name)
        ps = '<pose>%s</pose>' % pose_str(pose)
        if collide:
            self.items.append('<collision name="%s_c">%s<geometry>%s</geometry>%s</collision>'
                              % (nm, ps, geom, surf))
        if visual:
            sh = '' if shadows else '<cast_shadows>false</cast_shadows>'
            self.items.append('<visual name="%s_v">%s<geometry>%s</geometry>%s%s</visual>'
                              % (nm, ps, geom, mat or M['concrete'], sh))

    def box(self, center, size, mat=None, rpy=(0, 0, 0), **kw):
        self._geom('box', tuple(center) + tuple(rpy),
                   '<box><size>%s %s %s</size></box>' % tuple(f(s) for s in size), mat, **kw)

    def cyl(self, center, r, length, mat=None, rpy=(0, 0, 0), **kw):
        self._geom('cyl', tuple(center) + tuple(rpy),
                   '<cylinder><radius>%s</radius><length>%s</length></cylinder>' % (f(r), f(length)),
                   mat, **kw)

    def sph(self, center, r, mat=None, **kw):
        self._geom('sph', tuple(center), '<sphere><radius>%s</radius></sphere>' % f(r), mat, **kw)

    def mesh(self, uri, mat, pose=(0, 0, 0), collide=False, name=None, shadows=True):
        self._geom('mesh', pose, '<mesh><uri>%s</uri></mesh>' % uri, mat, collide=collide,
                   name=name, shadows=shadows)

    def cyl_between(self, p0, p1, r, mat=None, **kw):
        p0, p1 = np.array(p0, float), np.array(p1, float)
        d = p1 - p0
        length = float(np.linalg.norm(d))
        z = d / length
        x = np.cross([0, 0, 1], z) if abs(z[2]) < 0.99 else np.array([1.0, 0, 0])
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        rpy = rpy_of(np.column_stack([x, y, z]))
        self.cyl(tuple((p0 + p1) / 2), r, length, mat, rpy=rpy, **kw)

    def set_inertial(self, mass, ixx, iyy, izz, com=(0, 0, 0)):
        self.inertial = ('<inertial><pose>%s</pose><mass>%s</mass><inertia><ixx>%.3e</ixx><ixy>0</ixy>'
                         '<ixz>0</ixz><iyy>%.3e</iyy><iyz>0</iyz><izz>%.3e</izz></inertia></inertial>'
                         % (pose_str(com), f(mass), ixx, iyy, izz))

    def xml(self):
        body = ''.join(self.items)
        inert = self.inertial or ''
        return ('<model name="%s"><static>%s</static><pose>%s</pose><link name="link">%s%s</link>%s</model>\n'
                % (self.name, 'true' if self.static else 'false', pose_str(self.pose), inert, body,
                   self.extra))


def box_inertia(m, sx, sy, sz):
    return (m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12, m * (sx * sx + sy * sy) / 12)


def cyl_inertia(m, r, h):
    return (m * (3 * r * r + h * h) / 12, m * (3 * r * r + h * h) / 12, m * r * r / 2)


def dyn_box(name, center, size, mass, mat, yaw=0.0, mu=0.9):
    m = Model(name, tuple(center) + (0, 0, yaw), static=False)
    m.box((0, 0, 0), size, mat, surf=surface(mu))
    m.set_inertial(mass, *box_inertia(mass, *size))
    return m


def dyn_cyl(name, center, r, h, mass, mat, mu=0.9):
    m = Model(name, tuple(center), static=False)
    m.cyl((0, 0, 0), r, h, mat, surf=surface(mu))
    m.set_inertial(mass, *cyl_inertia(mass, r, h))
    return m


# ----------------------------------------------------------------------------- composite features

def slab_pose(start, yaw, angle, rise, thick=0.3, extra=0.0):
    """Pose/size of a box whose top face is a slope rising by `rise` at `angle` (rad), starting at
    ground point `start` (x, y, z) along heading `yaw`. extra lengthens it past the top."""
    run_len = rise / math.sin(angle) + extra
    r = rot((0, -angle, yaw))
    top_mid = np.array(start, float) + r @ np.array([run_len / 2, 0, 0])
    center = top_mid - r @ np.array([0, 0, thick / 2])
    return tuple(center), (run_len, thick), (0, -angle, yaw)


def add_slope(model, start, yaw, angle, rise, width, mat, thick=0.3, surf='', extra=0.0, solid=True, **kw):
    """Slope rising by `rise` at `angle` (rad) from ground point `start` along heading `yaw`; returns the
    horizontal run. The top is a tilted slab. solid=True fills the wedge under it with level boxes, so
    the slope is a solid wedge with a vertical face at its high edge (no hollow underside or overhang
    to drive under). The boxes are as long as the slab thickness allows without a gap under the slab,
    their tops 5 mm below the slope surface, and 2 mm narrower than the slab (no coplanar faces); the
    last one reaches out under the slab's high end face, which leans outward."""
    c, (length, t), rpy = slab_pose(start, yaw, angle, rise, thick, extra)
    model.box(c, (length, width, t), mat, rpy=rpy, surf=surf, **kw)
    run = rise / math.tan(angle)
    if solid:
        sa, ca = math.sin(angle), math.cos(angle)
        n = int(math.ceil(run / (t * ca * ca / sa) - 1e-9))
        ux, uy = math.cos(yaw), math.sin(yaw)
        x0, y0, z0 = start
        for k in range(1, n):
            s0, s1 = k * run / n, (k + 1) * run / n
            if k == n - 1:
                s1 = run + t * sa
            top = s0 * math.tan(angle) - 0.005
            sm = (s0 + s1) / 2
            model.box((x0 + ux * sm, y0 + uy * sm, z0 + top / 2), (s1 - s0, width - 0.004, top), mat,
                      rpy=(0, 0, yaw), surf=surf, **kw)
    return run


def slope_curb(model, start, yaw, angle, rise, width, side, height, mat, thick=0.15, **kw):
    """Curb or end wall standing on a slope made by add_slope (same start/yaw/angle/rise/width), along
    its long edge on `side` (+1: left of the uphill direction, -1: right), `height` above the surface."""
    run_len = rise / math.sin(angle)
    r = rot((0, -angle, yaw))
    c = np.array(start, float) + r @ np.array([run_len / 2, side * (width / 2 - thick / 2), height / 2])
    model.box(tuple(c), (run_len, thick, height), mat, rpy=(0, -angle, yaw), **kw)


def point_light(name, pos, rng=12.0, intensity=1.0, color=(1.0, 0.97, 0.9)):
    return ('<light name="%s" type="point"><pose>%s</pose><diffuse>%s %s %s 1</diffuse>'
            '<specular>0.2 0.2 0.2 1</specular><attenuation><range>%s</range><constant>0.3</constant>'
            '<linear>0.05</linear><quadratic>0.01</quadratic></attenuation><intensity>%s</intensity>'
            '<cast_shadows>false</cast_shadows></light>\n'
            % (name, pose_str(pos), f(color[0]), f(color[1]), f(color[2]), f(rng), f(intensity)))


def world_header(name, step=0.003, desc=''):
    return '''<?xml version="1.0"?>
<!--
  %s - Rover test world for Gazebo Harmonic (gz-sim 8).
  Developed by Rover Robotics (roverrobotics.com).
  %s
  Licence: Apache-2.0, like the roverrobotics_gazebo package. The Rover Robotics logo
  (models/rover_robotics_logo) is (c) Rover Robotics, a trademark, included with the company's
  permission and not covered by that licence. Third-party assets: worlds/ATTRIBUTION.md.
  Generated by roverrobotics_gazebo/worlds/generator/gen_worlds.py. Edit the generator, not this file.
-->
<sdf version="1.9">
<world name="%s">
<physics name="3ms" type="ignored">
  <max_step_size>%s</max_step_size>
  <real_time_factor>1</real_time_factor>
  <real_time_update_rate>%s</real_time_update_rate>
</physics>
<plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
<plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
<plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
<gravity>0 0 -9.8</gravity>
<scene>
  <ambient>0.45 0.45 0.47 1</ambient>
  <background>0.62 0.74 0.88 1</background>
  <shadows>true</shadows>
  <grid>false</grid>
</scene>
<light name="sun" type="directional">
  <cast_shadows>true</cast_shadows>
  <pose>0 0 30 0 0 0</pose>
  <diffuse>0.9 0.88 0.82 1</diffuse>
  <specular>0.3 0.3 0.3 1</specular>
  <direction>-0.4 0.25 -0.88</direction>
  <intensity>1.0</intensity>
</light>
<light name="sky_fill" type="directional">
  <cast_shadows>false</cast_shadows>
  <pose>0 0 30 0 0 0</pose>
  <diffuse>0.25 0.27 0.32 1</diffuse>
  <specular>0 0 0 1</specular>
  <direction>0.3 -0.5 -0.8</direction>
</light>
''' % (name, desc, name, f(step), f(1.0 / step))


def ground(size_x, size_y, center=(0, 0), tex='grass.png', tile=4.0, name='ground'):
    mesh = Mesh()
    mesh.quad((0, 0, 0), (1, 0, 0), (0, 1, 0), size_x, size_y, (size_x / tile, size_y / tile))
    uri = mesh.write(name)
    m = Model('ground_plane', (center[0], center[1], 0))
    m.items.append('<collision name="plane"><geometry><plane><normal>0 0 1</normal><size>%s %s</size>'
                   '</plane></geometry>%s</collision>' % (f(size_x), f(size_y), surface(1.0)))
    m.mesh(uri, textured(tex, 0.95), shadows=False, name='grass')
    return m


class Floors:
    """Visual-only textured floor patches (the ground plane carries the collision)."""

    def __init__(self, world_name):
        self.world = world_name
        self.mesh = {}

    def add(self, tex, x0, y0, x1, y1, z=0.004, tile=2.0):
        m = self.mesh.setdefault((tex, tile), Mesh())
        w, h = x1 - x0, y1 - y0
        m.quad(((x0 + x1) / 2, (y0 + y1) / 2, z), (1, 0, 0), (0, 1, 0), w, h, (w / tile, h / tile))

    def model(self):
        mdl = Model('floor_markings')
        for (tex, tile), mesh in sorted(self.mesh.items()):
            uri = mesh.write('%s_floor_%s_%s' % (self.world, tex.split('.')[0], str(tile).replace('.', 'p')))
            mdl.mesh(uri, textured(tex, 0.9) if tex.endswith('.png') else M[tex], shadows=False)
        return mdl


class Batch:
    """Merged visual meshes per material for many small static parts (one draw call each)."""

    def __init__(self, world_name, group, uv=True):
        self.world, self.group, self.uv = world_name, group, uv
        self.meshes = {}

    def get(self, mat):
        return self.meshes.setdefault(mat, Mesh())

    def attach(self, model, collide=False, surf=''):
        """collide=True also uses the merged mesh as one triangle-mesh collision (one shape
        instead of hundreds of primitives, which keeps the physics step cheap)."""
        for mat, mesh in sorted(self.meshes.items()):
            if mesh.empty():
                continue
            uri = mesh.write('%s_%s_%s' % (self.world, self.group, mat), uv=self.uv)
            model.mesh(uri, M[mat], name='batch_' + mat)
            if collide:
                model.items.append('<collision name="batch_%s_c"><geometry><mesh><uri>%s</uri></mesh>'
                                   '</geometry>%s</collision>' % (mat, uri, surf))
