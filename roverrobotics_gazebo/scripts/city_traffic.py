#!/usr/bin/env python3
"""Signals and scripted traffic for the rover_sidewalk world (started by world.launch.py for that world).

Developed by Rover Robotics (roverrobotics.com). Apache-2.0, like the roverrobotics_gazebo package.

Reads worlds/city_traffic.yaml (generated with the world). Everything runs on sim time from gz
(/world/<w>/clock), so the cycle is the same in every run and pauses with the simulation:

* Signals: a fixed-time cycle per crossing. The state is published on ROS
  /city/crossing_<a|b>/state (std_msgs/String 'green' | 'red', pedestrian signal) and
  /city/crossing_<a|b>/vehicle_state ('green' | 'amber' | 'red'), latched (transient local), on every
  change and at 2 Hz. The lens colours are changed through gz /world/<w>/material_color, on every change
  and again every 5 s (a lost message cannot leave a lens wrong for long).
* Traffic: each vehicle is a free body with gravity off, driven by gz VelocityControl
  (/model/<name>/cmd_vel). This node closes the loop on its pose (/world/<w>/dynamic_pose/info): lane
  centre, height and heading are held, speed follows the nearest constraint ahead: the stop line on amber
  (when it can still stop) and red, the vehicle in front, and any other non-static model (a robot, the
  drone) in the lane corridor. At the end of the road a vehicle is moved back to the start of its lane
  (gz set_pose) once that is clear. If this node stops, it commands zero velocity first; launch
  respawns it.
"""

import math
import multiprocessing as mp
import os
import queue
import signal
import sys
import threading
import time

import yaml

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.material_color_pb2 import MaterialColor
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as GzNode

OBST_R = 0.8         # radius assumed for a robot / drone (covers the Mega)
OBST_GAP = 1.2       # vehicle front stops this far from the obstacle's edge
OBST_LANE = 0.5      # extra lateral margin: a robot this close to the lane edge already counts as in it
CAR_GAP = 2.5        # bumper to bumper behind the vehicle in front
STOP_MARGIN = 0.3    # stop this far before the stop line
OBST_ZMAX = 2.4      # ignore models above this height (a drone flying over the traffic)
RATE = 50.0          # control loop, Hz (wall)


def service_worker(world, jobs, results, parent):
    """Runs in its own process: gz service calls (set_pose, scene/info). A gz-transport Python request()
    in a process that also has busy subscriptions (clock, poses) can stall for a long time, so the
    control process only publishes and subscribes and leaves the requests to this process."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.scene_pb2 import Scene
    from gz.transport13 import Node
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # exits with its parent (Ctrl-C goes to the parent)
    node = Node()
    last = 0.0
    while os.getppid() == parent:
        try:
            job = jobs.get(timeout=0.5)
        except queue.Empty:
            job = None
        if job is not None:
            name, x, y, yaw = job
            p = Pose()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, 0.0
            p.orientation.w, p.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
            ok, rep = node.request('/world/%s/set_pose' % world, p, Pose, Boolean, 2000)
            results.put(('pose', name, bool(ok and rep.data)))
        if time.time() - last > 3.0:
            last = time.time()
            ok, scene = node.request('/world/%s/scene/info' % world, Empty(), Empty, Scene, 5000)
            if ok:
                results.put(('models', {m.id: m.name for m in scene.model if not m.is_static}))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Signals:
    def __init__(self, cfg):
        s = cfg['signals']
        self.cycle, self.walk = float(s['cycle']), float(s['ped_walk'])
        self.g0, self.g1 = (float(v) for v in s['veh_green'])
        self.amber = float(s['veh_amber'])
        self.lit, self.dim = s['lit'], s['dim']
        self.cross = {k: v for k, v in cfg['crossings'].items() if not k.endswith('_lenses')}
        self.lenses = {k: cfg['crossings'][k + '_lenses'] for k in self.cross}

    def state(self, t, c):
        ph = (t - float(self.cross[c]['offset'])) % self.cycle
        ped = 'green' if ph < self.walk else 'red'
        if self.g0 <= ph < self.g1:
            veh = 'green'
        elif self.g1 <= ph < self.g1 + self.amber:
            veh = 'amber'
        else:
            veh = 'red'
        return ped, veh


class Traffic:
    def __init__(self, cfg_path):
        with open(cfg_path) as fh:
            cfg = yaml.safe_load(fh)
        self.world = cfg['world']
        self.sig = Signals(cfg)
        self.lanes = cfg['lanes']
        t = cfg['traffic']
        self.end, self.vmax = float(t['road_end']), float(t['speed'])
        self.road_hw = float(t['road_half_width'])
        self.acc, self.dec = float(t['accel']), float(t['decel'])
        self.veh = {v['name']: dict(v, v=0.0, hold=0.0) for v in t['vehicles']}
        ctx = mp.get_context('spawn')            # before any gz object exists in this process
        self.jobs, self.results = ctx.Queue(), ctx.Queue()
        self.worker = ctx.Process(target=service_worker, args=(self.world, self.jobs, self.results, os.getpid()),
                                  daemon=True)
        self.worker.start()

        self.gz = GzNode()
        self.lock = threading.Lock()
        self.sim_t = None
        self.poses = {}          # name -> (x, y, z, yaw) of top-level models
        self.ids = {}            # entity id -> name for top-level non-vehicle models
        self.gz.subscribe(Clock, '/world/%s/clock' % self.world, self._on_clock)
        self.gz.subscribe(Pose_V, '/world/%s/dynamic_pose/info' % self.world, self._on_pose)
        self.cmd = {n: self.gz.advertise('/model/%s/cmd_vel' % n, Twist) for n in self.veh}
        self.mat_pub = self.gz.advertise('/world/%s/material_color' % self.world, MaterialColor)

        rclpy.init(args=None)
        self.ros = rclpy.create_node('city_traffic')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = {c: (self.ros.create_publisher(String, '/city/crossing_%s/state' % c, qos),
                        self.ros.create_publisher(String, '/city/crossing_%s/vehicle_state' % c, qos))
                    for c in self.sig.cross}
        self.last_state = {}
        self.last_pub = 0.0
        self.last_mat = -1e9
        self.running = True

    # ------------------------------------------------------------------ gz callbacks
    def _on_clock(self, m):
        with self.lock:
            self.sim_t = m.sim.sec + m.sim.nsec * 1e-9

    def _on_pose(self, m):
        with self.lock:
            for p in m.pose:
                if p.name in self.veh or p.id in self.ids:
                    self.poses[p.name if p.name in self.veh else self.ids[p.id]] = (
                        p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def _results(self):
        """Replies from the service worker. 'models': the non-static top-level models (robots, drone,
        anything spawned later); their entries in dynamic_pose are world poses, the link entries in the
        same message are relative to their model, so only these ids are used."""
        while True:
            try:
                r = self.results.get_nowait()
            except queue.Empty:
                return
            if r[0] == 'models':
                ids = {i: n for i, n in r[1].items() if n not in self.veh}
                if sorted(ids.values()) != sorted(self.ids.values()):
                    self.ros.get_logger().info('vehicles yield to: %s' % (', '.join(sorted(ids.values())) or 'nothing'))
                with self.lock:
                    self.ids = ids
                    for name in list(self.poses):
                        if name not in self.veh and name not in ids.values():
                            del self.poses[name]
            elif r[0] == 'pose' and not r[2]:
                self.veh[r[1]]['hold'] = 0.0      # retry

    # ------------------------------------------------------------------ signals
    def _set_lens(self, name, col, lit):
        rgb = (self.sig.lit if lit else self.sig.dim)[col]
        m = MaterialColor()
        m.entity.name = name
        m.entity_match = MaterialColor.ALL
        for field in (m.ambient, m.diffuse):
            field.r, field.g, field.b, field.a = rgb[0], rgb[1], rgb[2], 1.0
        e = rgb if lit else (0.0, 0.0, 0.0)
        m.emissive.r, m.emissive.g, m.emissive.b, m.emissive.a = e[0], e[1], e[2], 1.0
        self.mat_pub.publish(m)

    def _signals(self, t, wall):
        changed = False
        for c in self.sig.cross:
            st = self.sig.state(t, c)
            if st != self.last_state.get(c):
                changed = True
                self.last_state[c] = st
                self.ros.get_logger().debug('crossing %s: pedestrian %s, vehicles %s (sim %.1f s)' % (c, st[0], st[1], t))
        if changed or wall - self.last_mat > 5.0:
            for c in self.sig.cross:
                ped, veh = self.last_state[c]
                for name, (kind, col) in self.sig.lenses[c].items():
                    self._set_lens(name, col, col == (ped if kind == 'ped' else veh))
            self.last_mat = wall
        if changed or wall - self.last_pub > 0.5:
            for c, (pp, pv) in self.pub.items():
                pp.publish(String(data=self.last_state[c][0]))
                pv.publish(String(data=self.last_state[c][1]))
            self.last_pub = wall

    # ------------------------------------------------------------------ traffic
    def _send(self, name, vx, vy=0.0, vz=0.0, wz=0.0):
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z, m.angular.z = vx, vy, vz, wz
        self.cmd[name].publish(m)

    def _teleport(self, name, x, y, yaw):
        self.jobs.put((name, x, y, yaw))

    def _traffic(self, t, dt):
        with self.lock:
            poses = dict(self.poses)
        # along-lane coordinate s = dir * x (increasing in the direction of travel)
        state = {}
        for n, v in self.veh.items():
            if n not in poses:
                continue
            lane = self.lanes[v['lane']]
            d = float(lane['dir'])
            x, y, z, yaw = poses[n]
            state[n] = (d * x, x, y, z, yaw, lane, d)
        others = [(n, p) for n, p in poses.items() if n not in self.veh and p[2] < OBST_ZMAX]
        for n, (s, x, y, z, yaw, lane, d) in state.items():
            v = self.veh[n]
            L, Wd = float(v['length']), float(v['width'])
            front, ly = s + L / 2, float(lane['y'])
            if t < v['hold']:
                if front < self.end:             # moved: the teleport has arrived
                    v['hold'] = 0.0
                else:
                    continue
            if front >= self.end:
                # back to the start of the lane when nothing is near it
                s0 = -self.end + L / 2
                clear = all(not (o[5] is lane and o[0] < s0 + L + 8.0) for m, o in state.items() if m != n)
                clear = clear and all(not (abs(p[1] - ly) < Wd / 2 + OBST_R and d * p[0] < s0 + L / 2 + 6.0)
                                      for _, p in others)
                self._send(n, 0.0)
                v['v'] = 0.0
                if clear:
                    self._teleport(n, d * s0, ly, 0.0 if d > 0 else math.pi)
                    v['hold'] = t + 2.0          # until the pose stream shows the new position
                continue
            limit = self.end + 1.0
            for c, cx in self.sig.cross.items():
                stop = d * float(cx['stop_west' if d < 0 else 'stop_east']) - STOP_MARGIN
                if front > stop + STOP_MARGIN + 0.2:
                    continue                      # already past the stop line
                # a robot on the crosswalk (anywhere across the road): yield at the stop line, any signal
                on_cw = any(float(cx['x0']) - 0.5 < p[0] < float(cx['x1']) + 0.5 and abs(p[1]) < self.road_hw
                            for _, p in others)
                ped, veh = self.sig.state(t, c)
                if veh == 'green' and not on_cw:
                    continue
                if veh == 'amber' and not on_cw and stop - front < v['v'] ** 2 / (2 * self.dec):
                    continue                      # too close to stop on amber: go
                limit = min(limit, stop)
            for m, o in state.items():
                if m != n and o[5] is lane and o[0] > s:
                    limit = min(limit, o[0] - float(self.veh[m]['length']) / 2 - CAR_GAP)
            for _, p in others:
                if abs(p[1] - ly) < Wd / 2 + OBST_R + OBST_LANE and d * p[0] + OBST_R > s - L / 2:
                    limit = min(limit, d * p[0] - OBST_R - OBST_GAP)
            room = limit - front
            vdes = 0.0 if room <= 0 else min(self.vmax, math.sqrt(2 * self.dec * room))
            vcmd = min(vdes, v['v'] + self.acc * dt) if vdes > v['v'] else vdes
            v['v'] = vcmd
            # hold lane centre, height and heading (body frame command)
            yaw_ref = 0.0 if d > 0 else math.pi
            ey = y - ly
            wvy = -2.0 * ey
            bvy = math.cos(yaw) * wvy                 # world y velocity in the body frame (yaw ~0 or ~pi)
            self._send(n, vcmd, bvy, -2.0 * z, -3.0 * wrap(yaw - yaw_ref))

    # ------------------------------------------------------------------ main loop
    def run(self):
        log = self.ros.get_logger()
        log.info('city_traffic: world %s, %d vehicles, crossings %s' % (self.world, len(self.veh), ', '.join(self.sig.cross)))
        t_prev = None
        period = 1.0 / RATE
        waited = time.time()
        while self.running and rclpy.ok():
            wall = time.time()
            with self.lock:
                t = self.sim_t
            if t is None:
                if wall - waited > 30:
                    log.warn('no clock from /world/%s/clock yet' % self.world)
                    waited = wall
                time.sleep(0.2)
                continue
            self._results()
            dt = 0.0 if t_prev is None else max(0.0, t - t_prev)
            t_prev = t
            self._signals(t, wall)
            if dt > 0 or t < 0.5:
                self._traffic(t, dt)
            rclpy.spin_once(self.ros, timeout_sec=0.0)
            time.sleep(max(0.0, period - (time.time() - wall)))

    def stop(self):
        self.running = False
        for n in self.veh:
            for _ in range(3):
                self._send(n, 0.0)


def main():
    cfg = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else None
    if cfg is None:
        from ament_index_python.packages import get_package_share_directory
        cfg = os.path.join(get_package_share_directory('roverrobotics_gazebo'), 'worlds', 'city_traffic.yaml')
    tr = Traffic(cfg)
    def _sig(*_):
        tr.running = False
    signal.signal(signal.SIGTERM, _sig)
    try:
        tr.run()
    except KeyboardInterrupt:
        pass
    finally:
        tr.stop()
        time.sleep(0.1)
        try:
            tr.ros.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
