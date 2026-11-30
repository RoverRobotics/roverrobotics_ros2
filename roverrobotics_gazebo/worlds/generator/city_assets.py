"""Procedural textures for the city features of rover_sidewalk (shopfronts, shop signs, house facades,
pickup plates). Called by gen_assets.py.

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.
"""

import os

import cv2
import numpy as np

import logo

PX = 256            # pixels per metre for the shopfronts


def _save(path, rgb):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, (np.clip(rgb, 0, 1) * 255).astype(np.uint8)[..., ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 9])


def _rect(img, x0, z0, x1, z1, rgb, H):
    """Fill a rectangle given in metres (x from the left, z from the bottom)."""
    img[int(round((H - z1) * PX)):int(round((H - z0) * PX)), int(round(x0 * PX)):int(round(x1 * PX))] = rgb


def shopfront(path, frame, riser, goods, rng, w=4.0, h=3.3):
    """Ground-floor shopfront, 4 x 3.3 m: pilasters, stall riser, display window with shelves of goods,
    glazed door on the right, transom and a plain fascia band (the sign board sits on it)."""
    img = np.ones((int(h * PX), int(w * PX), 3)) * np.array(frame)
    _rect(img, 0.15, 0.0, 2.65, 0.6, riser, h)                       # stall riser
    _rect(img, 0.25, 0.65, 2.55, 2.45, (0.10, 0.13, 0.16), h)        # window
    y0, y1 = int((h - 2.45) * PX), int((h - 0.65) * PX)
    x0, x1 = int(0.25 * PX), int(2.55 * PX)
    grad = np.linspace(0.85, 1.25, y1 - y0)[:, None, None]
    img[y0:y1, x0:x1] *= grad
    for zs in (0.95, 1.45, 1.95):                                      # shelves with goods
        _rect(img, 0.35, zs - 0.03, 2.45, zs, (0.55, 0.52, 0.48), h)
        x = 0.4
        while x < 2.35:
            gw = 0.08 + 0.12 * rng.random()
            gh = 0.10 + 0.22 * rng.random()
            col = np.array(goods[int(rng.integers(0, len(goods)))]) * (0.8 + 0.3 * rng.random())
            _rect(img, x, zs, min(x + gw, 2.4), zs + gh, col, h)
            x += gw + 0.03 + 0.06 * rng.random()
    for k in range(5):                                                 # reflections
        xa = int((0.4 + 0.45 * k) * PX)
        cv2.line(img, (xa, y1 - 10), (xa + 120, y0 + 10), (0.32, 0.38, 0.44), 6, cv2.LINE_AA)
    _rect(img, 1.38, 0.65, 1.42, 2.45, frame, h)                      # mullion
    _rect(img, 2.85, 0.0, 3.75, 2.3, np.array(frame) * 0.7, h)       # door frame
    _rect(img, 2.95, 0.9, 3.65, 2.2, (0.12, 0.15, 0.18), h)          # door glass
    _rect(img, 2.95, 0.1, 3.65, 0.8, np.array(riser) * 0.9, h)       # kick panel
    _rect(img, 3.52, 1.0, 3.56, 1.35, (0.80, 0.80, 0.78), h)         # handle
    _rect(img, 0.15, 2.45, 3.85, 2.7, np.array(frame) * 0.85, h)     # transom
    _rect(img, 0.0, 0.0, 0.15, h, np.array(frame) * 0.8, h)          # pilasters
    _rect(img, 3.85, 0.0, 4.0, h, np.array(frame) * 0.8, h)
    _save(path, img)


def shop_sign(path, text, sub, bg, fg):
    """Fascia sign face, 3.6 x 0.46 m -> 2048 x 262 (DejaVu Sans Bold, as the logo signs)."""
    c = np.ones((262, 2048, 3)) * np.array(bg)
    c[12:18, 40:2008] = fg
    c[244:250, 40:2008] = fg
    logo._text(c, text, 1024, 158, 92, fg, spacing=0.10)
    logo._text(c, sub, 1024, 222, 30, fg, spacing=0.05)
    _save(path, c)


def house_facade(path, siding, trim, window=(0.24, 0.32, 0.42), n=1024):
    """House front, mapped onto the whole facade (4-7 m wide x 6 m): clapboard siding, two windows on each
    floor either side of the centre (the door and porch are geometry)."""
    img = np.ones((n, n, 3)) * np.array(siding)
    for k in range(0, n, 26):                                          # clapboards
        img[k:k + 3] *= 0.82
        img[k + 3:k + 8] *= 1.04
    def win(u0, u1, v0, v1):
        x0, x1, y0, y1 = int(u0 * n), int(u1 * n), int((1 - v1) * n), int((1 - v0) * n)
        img[y0 - 12:y1 + 12, x0 - 12:x1 + 12] = trim
        grad = np.linspace(1.2, 0.8, y1 - y0)[:, None, None]
        img[y0:y1, x0:x1] = np.array(window)[None, None, :] * grad
        img[y0:y1, (x0 + x1) // 2 - 4:(x0 + x1) // 2 + 4] = trim
        img[(y0 + y1) // 2 - 4:(y0 + y1) // 2 + 4, x0:x1] = trim
    win(0.07, 0.27, 0.17, 0.40)
    win(0.73, 0.93, 0.17, 0.40)
    win(0.13, 0.36, 0.58, 0.80)
    win(0.64, 0.87, 0.58, 0.80)
    img[:20] = trim                                                    # eave board
    img[-14:] = np.array(trim) * 0.6
    _save(path, img)


def make(tex_dir, sign):
    """All city textures; sign = gen_assets.sign (small sign plates)."""
    rng = np.random.default_rng(20261124)
    goods = [(0.80, 0.30, 0.20), (0.90, 0.80, 0.55), (0.30, 0.50, 0.70), (0.85, 0.85, 0.82), (0.40, 0.65, 0.30)]
    shops = {
        'cafe': ((0.45, 0.10, 0.09), (0.20, 0.06, 0.05), 'CORNER CAFE', 'coffee + pastries',
                 (0.97, 0.94, 0.86), (0.45, 0.10, 0.09)),
        'bakery': ((0.90, 0.83, 0.68), (0.55, 0.40, 0.22), 'BAKERY', 'fresh bread daily',
                   (0.33, 0.20, 0.10), (0.96, 0.90, 0.75)),
        'rover': ((0.20, 0.21, 0.22), (0.10, 0.10, 0.11), None, None, None, None),
        'pharmacy': ((0.92, 0.93, 0.92), (0.10, 0.40, 0.28), 'PHARMACY', 'prescriptions + pickup',
                     (0.97, 0.98, 0.97), (0.10, 0.42, 0.28)),
    }
    for key, (frame, riser, text, sub, fg, bg) in shops.items():
        shopfront(os.path.join(tex_dir, 'shops', 'shopfront_%s.png' % key), frame, riser, goods, rng)
        if text:
            shop_sign(os.path.join(tex_dir, 'shops', 'sign_%s.png' % key), text, sub, bg, fg)
    house_facade(os.path.join(tex_dir, 'facade_house_blue.png'), (0.46, 0.58, 0.70), (0.93, 0.93, 0.90))
    house_facade(os.path.join(tex_dir, 'facade_house_cream.png'), (0.88, 0.82, 0.66), (0.97, 0.97, 0.95))
    house_facade(os.path.join(tex_dir, 'facade_house_sage.png'), (0.56, 0.64, 0.52), (0.95, 0.95, 0.92))
    for mid in (0, 1, 2, 9):
        sign('pickup_%d' % mid, 'PICKUP', 'robot delivery, ArUco %d' % mid, bg=(0.95, 0.78, 0.08), fg=(0.05, 0.05, 0.05))
