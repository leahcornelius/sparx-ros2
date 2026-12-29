"""Live fused map, shown in Studio, with a recording made at the same time. Never sends a drive command.

live    What the owner runs, through map.sh. Checks the robot, then starts the fused odometry, the map builder and
        the recorder, and speaks prompts. Press Enter to finish.
--minutes 0  No time limit. The recording is then split into parts, and the map is saved every few minutes.
--from  Continue a saved map. locate.py finds SparX on it first. The result is a new map, the original stays.
lab     The same live node fed from a recording in real time on isolated domain 71.

Publishes /tf (odom to base_footprint), /map and other slam_toolbox topics, and <prefix>/ topics of its own.
Sweeps taken while SparX turns faster than MAX_TURN are left out of the map. They smear, and shifted Drive01's map
by 5 degrees. They are still used for odometry and still recorded. See LIVE_MAP.md.
"""
import argparse
from collections import OrderedDict, deque
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import threading
import time
import zipfile
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from slam_toolbox.srv import SerializePoseGraph
import yaml

from experiment import rotate, save, stamp_ns
from field import FLOOR, Space, free
from shadow_odom import BASE, RELIABLE, Shadow
from tilt import LEAN, LIFTED, Tilt, agrees, join, onto

HERE = Path(__file__).resolve().parent
DATA = Path.home()/'sparx-data'
CONFIG = DATA/'analysis/v3-slam/precision.yaml'
SLAM = Path('/opt/ros/jazzy/lib/slam_toolbox/sync_slam_toolbox_node')
PREFIX = '/sparx/fusion'
MAX_TURN = 20.  # deg/s
REDRAW = 3.  # s between drawings of the whole map. Every second cost over a third of the map builder's work after 70 minutes
# RF2O takes sweeps best effort. Sent whole between programs on this PC, every one was lost in rehearsal and RF2O
# never answered. Small packets arrive. Added to the shell's settings, which otherwise stay as they are.
PACKETS = ('<CycloneDDS><Domain><General><MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1152B</FragmentSize>'
           '</General></Domain></CycloneDDS>')
PART = 600.  # s, length of one part of a recording with no time limit
SAVE_EVERY = 120.  # s between saves of the map while it runs. Longer when the map is so big that saving takes a while
SAVE_ROOM = 512*1024**2  # bytes free, below which the map is only saved at the end
SAVED = ('map.npz', 'map.pgm', 'map.yaml', 'studio.zip', 'map.png', 'map.json', 'map.data', 'map.posegraph')
MOVED = 'SparX was moved, so the map is paused. Stand them where the map is finished and keep them still'
OTHERS = re.compile('slam_toolbox|cartographer|rtabmap|rf2o|laserodometry|sparx_fusion')


def setting(name, value):
    """A shorter time for rehearsals. Only on the isolated test domain, never with the robot."""
    return float(os.environ.get('SPARX_REHEARSE_'+name, value)) if os.environ.get('ROS_DOMAIN_ID') == '71' else value


TOGETHER = ('setpriv', '--pdeathsig', 'INT')


class Steady:
    """Printing that cannot stop a program when whoever was reading has gone, such as a closed window."""
    def __init__(self, stream):
        self.stream = stream

    def __getattr__(self, name):
        return getattr(self.stream, name)

    def attempt(self, what, *args):
        try:
            return what(*args)
        except (OSError, ValueError):
            try:
                os.dup2(os.open(os.devnull, os.O_WRONLY), self.stream.fileno())
            except (OSError, ValueError):
                pass

    def write(self, text):
        return self.attempt(self.stream.write, text)

    def flush(self):
        return self.attempt(self.stream.flush)


def point(link, target):
    """Make or change a link in one step, so there is never a moment without one."""
    new = link.with_name('.'+link.name)
    new.unlink(missing_ok=True)
    new.symlink_to(target)
    os.replace(new, link)


def settle(path):
    """Wait until a file or folder is really on the disk."""
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def store(folder, final, asked=False):
    """Finish one save of the map, in its own program so that tracking never waits for it.

    node/saves/0003 holds a whole save. node/current points at it, and node/map.posegraph and the rest go through
    current. Only that one link changes, and only after every file is on the disk, so a crash leaves the last good save
    in place. At the end the files move into node itself, which then looks as it always has.

    A save that Studio asked for is also kept, in node/keeps, with node/kept pointing at the newest one.
    """
    node, about = folder.parent.parent, folder/'about.json'
    if about.exists():
        d, grid = json.loads(about.read_text()), np.load(folder/'grid.npy')
        info = SimpleNamespace(height=grid.shape[0], width=grid.shape[1], resolution=d['resolution'],
                               origin=SimpleNamespace(position=SimpleNamespace(x=d['origin'][0], y=d['origin'][1])))
        keep(SimpleNamespace(data=grid.ravel(), info=info), d['end'], folder, d['start'])
        about.unlink()
        (folder/'grid.npy').unlink()
    missing = [n for n in SAVED if not (folder/n).is_file() or not (folder/n).stat().st_size]
    if missing:
        raise RuntimeError('Not saved: '+', '.join(missing))
    for f in (*folder.iterdir(), folder):
        settle(f)
    point(node/'current', Path('saves')/folder.name)
    for n in SAVED:
        if not (node/n).exists():
            point(node/n, Path('current')/n)
    if asked:
        mine = node/'keeps'/folder.name
        mine.mkdir(parents=True)
        for n in SAVED:
            os.link(folder/n, mine/n)
        settle(mine)
        point(node/'kept', Path('keeps')/folder.name)
        for old in mine.parent.iterdir():
            if old != mine:
                shutil.rmtree(old)
    settle(node)
    for old in folder.parent.iterdir():
        if old != folder:
            shutil.rmtree(old)
    if final:
        for n in SAVED:
            new = node/('.'+n)
            new.unlink(missing_ok=True)
            os.link(folder/n, new)
            os.replace(new, node/n)
        settle(node)
        (node/'current').unlink()
        shutil.rmtree(folder.parent)


class LiveMap(Shadow):
    def __init__(self, out, start=None):
        self.begin, self.place = start, (0., 0., 0.)
        self.mounts, self.static = {}, None
        super().__init__(out, '', PREFIX)
        # RF2O reads the laser's mounting only once. Over Wi-Fi it can arrive after the first sweep, as it did on the
        # first live try, so RF2O and the map builder get it from this node instead.
        self.static = self.create_publisher(TFMessage, PREFIX+'/tf_static', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.command[self.command.index('/tf_static:=/tf_static')] = '/tf_static:='+PREFIX+'/tf_static'
        # If this program is killed its helpers must stop too, or they would go on publishing an old map.
        self.command = [*TOGETHER, *self.command]
        self.saving, self.good, self.saves, self.due, self.ending = None, None, 0, np.inf, False
        self.space = Space(out)
        self.turning, self.scans = deque(maxlen=400), OrderedDict()
        self.slam, self.active, self.said = None, False, False
        self.grid, self.grids, self.used, self.skipped, self.correction, self.last = None, 0, 0, 0, None, None
        self.foreign = set()
        self.recent = deque(maxlen=20)
        # Where SparX is after leaning over: ok, leaning, or lost until they are found on the map again.
        self.tilt, self.state, self.leaned, self.shift = Tilt(), 'ok', 0, (0., 0., 0.)
        self.search = None
        self.motion = self.create_publisher(TFMessage, '/tf', 100)
        self.mapper = self.create_publisher(LaserScan, PREFIX+'/scan_map', RELIABLE)
        self.create_subscription(TFMessage, '/tf', self.on_motion, 200)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.change = self.create_client(ChangeState, '/slam_toolbox/change_state')
        self.store = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

    def spin(self, seconds, until=None):
        end = time.monotonic()+seconds
        while rclpy.ok() and time.monotonic() < end and not self.error:
            if until and until():
                return True
            rclpy.spin_once(self, timeout_sec=.02)
        return bool(until and until())

    def alone(self):
        """Two sources for the same transform or map would fight, so refuse to start beside one."""
        self.spin(3)
        found = [n for n in self.get_node_names() if n != self.get_name() and OTHERS.search(n.lower().replace('_node', ''))]
        found += [t for t in ('/map', PREFIX+'/odom_shadow') if self.count_publishers(t) > (t != '/map')]
        found += sorted(self.foreign)
        if found:
            raise RuntimeError('Already running, stop it first: '+', '.join(map(str, found)))

    def find(self):
        """Where SparX is on the saved map, from two seconds of still laser views."""
        import locate
        if not self.spin(20, lambda: self.first_scan is not None and len(self.recent) == 20):
            raise RuntimeError('No laser sweeps to find SparX with')
        views = list(self.recent)
        mount = self.tf.lookup_transform(BASE, views[0].header.frame_id, Time())
        seen = locate.load(self.begin).find(locate.points(views, mount))
        self.place = tuple(seen['pose'])
        save(self.out/'found.json', dict(map=str(home(self.begin)), **seen))
        x, y, a = self.place
        text = f"{x:.2f} m, {y:.2f} m, {np.degrees(a):.0f} degrees. {seen['fit']:.0%} of the laser view fits, next best place {seen['next_best']:.0%}"
        if not seen['sure']:
            raise RuntimeError('SparX could not tell where they are on that map. Best guess '+text)
        print('FOUND', text, flush=True)

    def where(self):
        """SparX on the map, in m, m and degrees."""
        if self.last and self.correction:
            (x, y, a), (px, py, b) = self.correction, self.last
            return [float(v) for v in (x+np.cos(a)*px-np.sin(a)*py, y+np.sin(a)*px+np.cos(a)*py, np.degrees(a+b))]

    def summary(self, finished=False):
        return dict(error=self.error, grids=self.grids, sweeps_mapped=self.used, sweeps_left_out_turning=self.skipped, sweeps_left_out_leaning=self.leaned,
                    end_on_map_m_deg=self.where(), max_turn_deg_s=MAX_TURN, finished=finished,
                    saved_utc=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))

    def begin_save(self, final=False, keep=False):
        """Ask the map builder for its own file, needed to continue this map later. tend_save() does the rest."""
        self.saves += 1
        if keep:  # Until this one is whole there is none, so that nobody goes on from an older one by mistake.
            (self.out/'kept').unlink(missing_ok=True)
            (self.out/'keep').unlink()
        folder, i = self.out/'saves'/f'{self.saves:04d}', self.grid.info
        folder.mkdir(parents=True)
        np.save(folder/'grid.npy', np.asarray(self.grid.data, np.int8).reshape(i.height, i.width))
        save(folder/'about.json', dict(resolution=i.resolution, origin=[i.origin.position.x, i.origin.position.y],
                                       start=self.place, end=self.where()))
        save(folder/'map.json', self.summary(final))
        answer = self.store.call_async(SerializePoseGraph.Request(filename=str(folder/'map')))
        self.saving = SimpleNamespace(folder=folder, answer=answer, child=None, since=time.monotonic(), final=final, keep=keep)

    def tend_save(self):
        """Move a save on by one step without waiting for anything. A failed save is dropped, the last good one stays."""
        s = self.saving
        if s is None:
            return
        took, problem = time.monotonic()-s.since, None
        if s.child is None:
            if s.answer.done():
                self.due = time.monotonic()+max(setting('SAVE_EVERY', SAVE_EVERY), 30*took)
                if s.answer.result().result == 0:
                    s.child = subprocess.Popen(['nice', sys.executable, '-B', __file__, 'store', str(s.folder),
                                                *(['--final'] if s.final else []), *(['--keep'] if s.keep else [])], stdin=subprocess.DEVNULL)
                else:
                    problem = 'the map builder could not write its file'
        elif s.child.poll() is not None:
            if s.child.returncode == 0:
                self.good, self.saving = s.folder, None
            else:
                problem = 'the files could not be written'
        if took > 200 and self.saving and not problem:
            problem = 'it took too long'
            if s.child is None:
                self.store.remove_pending_request(s.answer)
            else:
                s.child.kill()
                s.child.wait()
        if problem:
            self.saving, self.due = None, max(time.monotonic()+30, self.due if self.due < np.inf else 0)
            print('NOT SAVED this time,', problem, flush=True)

    def autosave(self):
        self.tend_save()
        keep = (self.out/'keep').exists()
        if self.saving is None and not self.ending and self.said and self.grid is not None and (keep or time.monotonic() >= self.due):
            graph = self.out/'map.posegraph'
            if self.space.free < SAVE_ROOM+(4*graph.stat().st_size if graph.exists() else 0):
                print('NOT SAVED this time, the disk is almost full', flush=True)
                self.due = time.monotonic()+600
                if keep:
                    (self.out/'kept').unlink(missing_ok=True)
                    (self.out/'keep').unlink()
            else:
                self.begin_save(keep=keep)

    def wait_save(self):
        while self.saving and (self.saving.child or self.slam.poll() is None):
            rclpy.spin_once(self, timeout_sec=.02)
            self.tend_save()

    def finish_save(self):
        """The last save, after any that is still under way."""
        self.ending = True
        self.wait_save()
        if (self.out/'keep').exists():
            self.begin_save(keep=True)
            self.wait_save()
        self.begin_save(final=True)
        mine = self.saving.folder
        self.wait_save()
        if self.good != mine:
            raise RuntimeError('The end of the map could not be saved'+(', only up to an earlier save' if self.good else ''))

    def start_slam(self):
        params = yaml.safe_load(CONFIG.read_text())['slam_toolbox']['ros__parameters']
        if params.get('map_file_name') or params['mode'] != 'mapping':
            raise ValueError('Only a fresh map is supported')
        params.update(use_sim_time=False, use_lifecycle_manager=False, enable_interactive_mode=False, base_frame=BASE,
                      odom_frame='odom', map_frame='map', restamp_tf=True, scan_topic=PREFIX+'/scan_map', map_update_interval=REDRAW)
        if self.begin:
            params.update(map_file_name=str(self.begin/'map'), map_start_pose=list(self.place))
        # Restamped, or map to odom goes stale while turning sweeps are left out and Studio hides the map.
        file = self.out/'slam.yaml'
        file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        self.log = (self.out/'slam.log').open('x')
        self.slam = subprocess.Popen([*TOGETHER, str(SLAM), '--ros-args', '--params-file', str(file), '-r', '__node:=slam_toolbox',
                                      '-r', '/tf_static:='+PREFIX+'/tf_static'],
                                     stdout=self.log, stderr=subprocess.STDOUT)
        if not self.spin(15, self.change.service_is_ready):
            raise RuntimeError('The map builder did not start')
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            answer = self.change.call_async(ChangeState.Request(transition=Transition(id=step)))
            # A map from hours of driving takes a while to read back.
            if not self.spin(120 if self.begin else 15, answer.done) or not answer.result().success:
                raise RuntimeError('The map builder did not become active')
        if not self.spin(10, lambda: self.mapper.get_subscription_count() == 1):
            raise RuntimeError('The map builder is not listening')
        self.active = True

    def on_tf(self, msg):
        super().on_tf(msg)
        self.mounts.update({t.child_frame_id: t for t in msg.transforms})
        self.static.publish(TFMessage(transforms=list(self.mounts.values())))
        if self.first_scan is None:
            self.seen = None  # settle again, so RF2O has the full set before its first sweep

    def ready(self, msg):
        if self.first_scan is None and self.static.get_subscription_count() == 0:
            self.seen = None
            return False
        return super().ready(msg)

    def on_imu(self, msg):
        super().on_imu(msg)
        if self.rot is not None:
            w, a = msg.angular_velocity, msg.linear_acceleration
            self.tilt.imu(stamp_ns(msg.header), *rotate(self.rot, np.array([[w.x, w.y, w.z], [a.x, a.y, a.z]])))
        w = msg.angular_velocity
        self.turning.append((stamp_ns(msg.header), np.degrees(np.sqrt(w.x**2+w.y**2+w.z**2))))

    def on_scan(self, msg):
        self.scans[stamp_ns(msg.header)] = msg
        self.recent.append(msg)
        while len(self.scans) > 200:
            self.scans.popitem(last=False)
        super().on_scan(msg)

    def on_motion(self, msg):
        for t in msg.transforms:
            pair = t.header.frame_id, t.child_frame_id
            if pair == ('map', 'odom'):
                p, q = t.transform.translation, t.transform.rotation
                self.correction = p.x, p.y, 2*np.arctan2(q.z, q.w)
            if t.child_frame_id in (BASE, 'odom') and self.last is None:
                self.foreign.add(f'transform {pair[0]} to {pair[1]}')

    def on_map(self, msg):
        self.grid = msg
        self.grids += 1

    def view(self, scans):
        import locate
        return locate.points(scans, self.tf.lookup_transform(BASE, scans[0].header.frame_id, Time()))

    def chart(self):
        import locate
        i = self.grid.info
        return locate.Finder(np.asarray(self.grid.data, np.int8).reshape(i.height, i.width), i.resolution,
                             (i.origin.position.x, i.origin.position.y))

    def lose(self, why):
        if self.state != 'lost':
            print('LOST', why, flush=True)
        self.state, self.search = 'lost', None

    def upright(self, ns, scan):
        """Whether this sweep may go on the map. Leaning sweeps never do. If SparX may have been moved they are found first."""
        lean = self.tilt.worst(ns)
        if lean is not None and lean > LEAN:
            if lean > LIFTED:
                self.lose('SparX was picked up or tipped')
            elif self.state == 'ok':
                self.state = 'leaning'
        elif self.state == 'leaning':
            fits = agrees(self.chart(), self.view([scan]), np.array([*self.where()[:2], np.radians(self.where()[2])])) \
                if self.grid is not None and self.where() else None
            if fits is False:
                self.lose('SparX leaned over and the map no longer fits')
            else:
                self.state = 'ok'
        elif self.state == 'lost':
            self.look(ns)
        self.leaned += self.state != 'ok'
        return self.state == 'ok'

    def look(self, ns):
        """Find SparX on the map being made, once they stand still. It takes seconds, so it runs beside the tracking."""
        if self.grid is None or not self.last or not self.correction:
            return
        if self.tilt.still(ns) < 2.5:
            self.search = None
        elif self.search is None and len(self.recent) == 20:
            box, views, chart = {}, list(self.recent), self.chart()

            def work():
                try:
                    box.update(chart.find(self.view(views)))
                except (ValueError, IndexError) as e:
                    box.update(sure=False, why=str(e))
            t = threading.Thread(target=work, daemon=True)
            t.start()
            self.search = t, box, ns
        elif self.search and not self.search[0].is_alive():
            _, box, began = self.search
            if box['sure']:
                self.shift = join(onto(self.correction, self.last, box['pose']), self.shift)
                self.state, self.search = 'ok', None
                print(f"PLACED {box['pose'][0]:.2f} m, {box['pose'][1]:.2f} m. {box['fit']:.0%} of the laser view fits", flush=True)
            elif ns-began > 5e9:
                self.search = None

    def report(self, stamp, level, message, **values):
        if self.state == 'lost':
            level, message = DiagnosticStatus.ERROR, MOVED
        super().report(stamp, level, message, place=self.state, **values)

    def publish(self, o):
        o = o._replace(pose=np.array(join(self.shift, o.pose)))
        super().publish(o)
        scan = self.scans.pop(o.stamp, None)
        if scan is None or not self.active or not (o.calibrated or self.last):
            return
        x, y, yaw = self.last = tuple(map(float, o.pose))
        t = TransformStamped(child_frame_id=BASE)
        t.header.stamp, t.header.frame_id = scan.header.stamp, 'odom'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = float(np.sin(yaw/2)), float(np.cos(yaw/2))
        self.motion.publish(TFMessage(transforms=[t]))
        rate = [w for ns, w in self.turning if o.stamp-50_000_000 <= ns <= o.stamp+100_000_000]
        if not self.upright(o.stamp, scan):
            pass
        elif rate and np.median(rate) < MAX_TURN:
            self.mapper.publish(scan)
            self.used += 1
        else:
            self.skipped += 1
        if not self.said:
            self.said, self.due = True, time.monotonic()+setting('SAVE_EVERY', SAVE_EVERY)
            print('MAPPING', flush=True)

    def heartbeat(self):
        super().heartbeat()
        if self.slam is not None and self.slam.poll() is not None:
            self.error = self.error or f'The map builder stopped with code {self.slam.returncode}'
        self.autosave()

    def keep_last(self):
        """When the end could not be saved, the last good save is the map, with the reason beside it."""
        self.ending = True
        current, file = self.out/'current', self.out/'map.json'
        if self.saving and self.saving.child:
            try:
                self.saving.child.wait(30)
            except subprocess.TimeoutExpired:
                self.saving.child.kill()
                self.saving.child.wait()
        self.saving = None
        if current.exists():
            store(current.resolve(), True)
        elif not (self.out/'map.posegraph').exists() and self.grid is not None:
            keep(self.grid, self.where(), self.out, self.place)
        shutil.rmtree(self.out/'saves', ignore_errors=True)
        if self.error or not file.exists():
            when = json.loads(file.read_text())['saved_utc'] if file.exists() else None
            save(self.out/'.map.json', dict(self.summary(), saved_utc=when))
            os.replace(self.out/'.map.json', file)

    def close(self):
        try:
            self.keep_last()  # Everything is saved before anything is stopped or said.
        except (OSError, RuntimeError, ValueError) as e:
            self.error = self.error or f'Saving the map ended badly: {e}'
        if self.slam is not None and self.slam.poll() is None:
            self.slam.send_signal(signal.SIGINT)
            try:
                self.slam.wait(6)
            except subprocess.TimeoutExpired:
                self.slam.kill()
                self.slam.wait()
        super().close()
        end = self.where()
        if end:
            print(f'ENDED {end[0]:.2f} m, {end[1]:.2f} m, {(end[2]+180) % 360-180:.0f} degrees', flush=True)


def keep(m, end, out, start=(0., 0., 0.)):
    """The last map as numbers, as a picture, and in the format ROS navigation reads."""
    grid = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
    res, x0, y0 = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    np.savez_compressed(out/'map.npz', grid=grid, resolution=res, origin=[x0, y0, 0.])
    pixels = np.full(grid.shape, 205, np.uint8)
    pixels[(grid >= 0) & (grid <= 25)] = 254
    pixels[grid >= 65] = 0
    (out/'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (grid.shape[1], grid.shape[0])+pixels[::-1].tobytes())
    (out/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm', mode='trinary', resolution=float(res), negate=0,
                                                    origin=[float(x0), float(y0), 0.], occupied_thresh=.65, free_thresh=.25)))
    with zipfile.ZipFile(out/'studio.zip', 'w', zipfile.ZIP_DEFLATED) as z:  # for Import ZIP on Studio's Maps page
        for n in ('map.pgm', 'map.yaml'):
            z.write(out/n, n)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(np.where(grid < 0, .8, 1-grid/100.), cmap='gray', vmin=0, vmax=1, origin='lower', interpolation='nearest',
              extent=[x0, x0+res*grid.shape[1], y0, y0+res*grid.shape[0]])
    ax.plot(*start[:2], 'o', color='#3B6D11', label='Start')
    if end:
        ax.plot(*end[:2], 's', color='#993C1D', label='End')
    ax.set(xlabel='m', ylabel='m', aspect='equal', title='Live fused map')
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(out/'map.png', dpi=110)
    plt.close(fig)


def node(out, seconds, domain, start=None):
    sys.stdout = Steady(sys.stdout)
    if os.environ.get('ROS_DOMAIN_ID') != str(domain):
        raise SystemExit('Wrong ROS domain')
    out.mkdir(parents=True)
    # ROS must outlive Ctrl+C, so the map can still be saved.
    done = threading.Event()
    rclpy.init(args=[], domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: done.set())
    parent = os.getppid()  # If the command that started this has gone, nobody can end it, so it ends by itself.
    n = LiveMap(out, start)
    try:
        n.alone()
        n.start_rf2o()
        if start:
            n.find()
        n.start_slam()
        print('STARTED', flush=True)
        n.spin(seconds or np.inf, lambda: done.is_set() or os.getppid() != parent)
        if n.grid is not None and not n.error:
            n.finish_save()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    except RuntimeError as e:
        n.error = n.error or str(e)
    finally:
        n.close()
        n.destroy_node()
        rclpy.try_shutdown()
    if n.error:
        print('FAILED', n.error, flush=True)
        raise SystemExit(1)
    print('SAVED', out, flush=True)


class Checks:
    """The usual acceptance checks for finished parts, one at a time in a low-priority program of their own, so that
    neither the recording nor its memory feels them. A part that fails says nothing about the others."""
    def __init__(self):
        self.waiting, self.running, self.failed = deque(), None, []

    def add(self, folder):
        self.waiting.append(folder)
        self.tend()

    def tend(self):
        if self.running and self.running[1].poll() is not None:
            folder, child = self.running
            self.running = None
            if child.returncode == 0:
                print('ACCEPTED', folder, flush=True)
            else:
                self.failed.append(folder)
                said = (folder/'check.log').read_text().strip().splitlines()
                print('REJECTED', folder, said[-1] if said else 'The check stopped', flush=True)
        if self.waiting and not self.running:
            folder = self.waiting.popleft()
            with (folder/'check.log').open('w') as log:
                self.running = folder, subprocess.Popen(['nice', sys.executable, '-B', __file__, 'check', str(folder)],
                                                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)

    def finish(self):
        while self.waiting or self.running:
            self.tend()
            time.sleep(.1)


def check(session):
    """What a short recording must pass, for one part."""
    import field
    try:
        with (session/'arrivals.csv').open() as f:
            rows = [line.split(',')[1] for line in f][1:]
        if len(rows) < 2 or int(rows[-1])-int(rows[0]) < 30e9:
            raise ValueError('Too short to use')
        field.inspect(session/'bag', session)
    except Exception as e:
        if not (session/'quality.json').exists():  # Studio reads the verdict of every part from here.
            save(session/'quality.json', {'pass': False, 'problem': str(e)})
        if json.loads((session/'delivery.json').read_text())['silence_failed']:
            raise SystemExit('A sensor went silent for over a second')
        raise SystemExit(' '.join(str(e).split()) or type(e).__name__)


def recorder(session, seconds):
    """field.py's passive recorder and its acceptance checks, stopped early by a file. No limit when seconds is 0."""
    import field
    last, parent = session/'finishing', os.getppid()
    space, checks, parts, closed, full = Space(session), Checks(), [session], deque(), []

    def stop():
        while closed:
            checks.add(closed.popleft())
        checks.tend()
        if space.free < FLOOR and not full:
            full.append(True)
            print(f'LOW DISK {space.free/1024**3:.1f} GiB free. The recording stops here', flush=True)
        return bool(full) or (session/'stop').exists() or (parts[-1]/'stop').exists() or os.getppid() != parent

    def another():
        if last.exists():  # Too late to start one, it would be too short to use.
            return None
        new = session.with_name(f'{session.name}-part{len(parts)+1:02d}')
        new.mkdir()
        save(new/'trial.json', dict(json.loads((session/'trial.json').read_text()), part=len(parts)+1,
                                    start_utc=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')))
        closed.append(parts[-1])  # by the time stop() is next asked
        parts.append(new)
        print('PART', len(parts), new, flush=True)
        return new

    got, elapsed, monitor = field.collect(session, seconds or np.inf, int(os.environ['ROS_DOMAIN_ID']), stop=stop,
                                          split=None if seconds else setting('PART', PART), another=another)
    if len(parts) > 1:
        checks.waiting.extend((*closed, parts[-1]))
        checks.finish()
        print('RECORDED', len(parts)-len(checks.failed), 'of', len(parts), 'parts', flush=True)
        raise SystemExit(3 if checks.failed else 0)
    if got is None or elapsed < 30:
        raise SystemExit('Too short to use')
    field.inspect(session/'bag', session)
    if monitor.failed:
        raise SystemExit('A sensor went silent for over a second')
    print('RECORDED', session/'bag', flush=True)


class Child:
    """A program in its own session, so Ctrl+C reaches this one first and each stops in order."""
    def __init__(self, name, *args, log=None, **settings):
        self.name, self.lines, self.log = name, [], log and log.open('w', buffering=1)
        self.p = subprocess.Popen([sys.executable, '-B', __file__, *map(str, args)], cwd=HERE, stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                                  env=dict(os.environ, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1', **settings))
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        for line in self.p.stdout:
            self.lines.append(line.rstrip())
            if self.log:
                try:
                    self.log.write(line)
                except OSError:  # A full disk must not block the program by leaving its output unread.
                    pass
            if len(self.lines) > 3000:  # Drop old counts from the recorder. They are still in the log.
                self.lines[:2000] = [s for s in self.lines[:2000] if not s[:1].isdigit()][-1000:]

    def said(self, word):
        return [s for s in list(self.lines) if s.startswith(word)]

    def saw(self, word):
        return bool(self.said(word))

    def wait_for(self, word, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end and self.p.poll() is None and not self.saw(word):
            time.sleep(.1)
        return self.saw(word)

    def finish(self, seconds):
        try:
            self.p.wait(seconds)
        except subprocess.TimeoutExpired:
            self.p.kill()
            self.p.wait()
        self.reader.join(5)
        if self.log:
            self.log.close()
        return self.p.returncode


def home(folder):
    """The map's own folder, also for a kept save of it."""
    return folder.parent if folder.name == 'kept' else folder


def wanted(node):
    """What to go on from: the whole map, or the save that was asked for when the driving after it was not wanted.

    Studio leaves node/dropped then. A node/keep that is still there was never answered, so an older kept save is not
    the one that was asked for."""
    kept = node/'kept'
    if (node/'dropped').exists() and not (node/'keep').exists() and (kept/'map.posegraph').is_file():
        return kept
    return node


def saved(name):
    """Folder of the newest saved map that can be continued, or the newest one with that name."""
    found = [p.parent for p in sorted((DATA/'live-maps').glob('*/node/map.posegraph'))
             if name == 'last' or p.parent.parent.name.split('-', 1)[1] == name]
    if not found:
        raise SystemExit(f'No saved map called {name} that can be continued')
    return wanted(found[-1])


def progress(stage, **more):
    """For Studio, beside the words for people. Printed before the spoken words of the same moment."""
    print('PROGRESS', json.dumps(dict(stage=stage, **{k: v for k, v in more.items() if v is not None})), flush=True)


def reason(e):
    """One plain line for why it stopped."""
    lines = [s.strip() for s in str(e).splitlines() if s.strip()] or ['Stopped' if isinstance(e, KeyboardInterrupt) else type(e).__name__]
    failed = [s[7:] for s in lines if s.startswith('FAILED ')]
    return failed[0] if failed else '. '.join(lines[1:]) if lines[0] == 'NOT READY' and lines[1:] else lines[0]


def live(a):
    sys.stdout = Steady(sys.stdout)
    # A closed window or a polite kill ends the run as Ctrl+C does, so the map is still saved.
    for s in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(s, signal.default_int_handler)
    a.told = False
    progress('checking')
    try:
        run_live(a)
    except BaseException as e:
        if not a.told:
            progress('failed', reason=reason(e))
        raise


def run_live(a):
    import guide
    import run_test
    import studio_maps
    guide.live_check(SimpleNamespace(step='map-drive', power=a.power, ready='limited', live42=True), os.environ)
    if a.minutes != 0 and not 1 <= a.minutes <= 10:
        raise SystemExit('Choose 1 to 10 minutes, or 0 to run until Enter')
    if free(DATA) < FLOOR:
        raise SystemExit('Less than 2 GiB free on this PC')
    found = run_test.ready(600)
    if found:
        raise SystemExit('NOT READY\n'+'\n'.join(found))
    start = saved(a.start) if a.start else None
    if start:
        print('Continuing', home(start).parent.name, 'as a new copy. The original is not changed.')
    when = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out = DATA/'live-maps'/f'{when}-{a.name}'
    session = DATA/'field'/f'{when}-{a.power}-drive'
    with guide.exclusive():
        out.mkdir(parents=True)
        voice, mapper, rec = run_test.Voice(a.quiet), None, None
        live_at = problem = None
        saving = False
        def elapsed():
            return None if live_at is None else round(time.monotonic()-live_at)
        try:
            progress('settling')
            voice.say('Starting. Hands off, do not drive yet.')
            mapper = Child('map', 'node', out/'node', a.minutes*60+180 if a.minutes else 0, os.environ['ROS_DOMAIN_ID'],
                           *(['--start', start] if start else []), log=out/'map.log',
                           CYCLONEDDS_URI=','.join(filter(None, [os.environ.get('CYCLONEDDS_URI'), PACKETS])))
            if start:
                progress('finding')
            if not mapper.wait_for('STARTED', 300 if start else 60):
                raise SystemExit('The live map did not start\n'+'\n'.join(mapper.lines[-5:]))
            for line in mapper.said('FOUND'):
                print('First look: SparX is at', line[6:], flush=True)
            progress('settling')
            session.mkdir(parents=True)
            save(session/'trial.json', dict(trial='drive', power=a.power, seconds=a.minutes*60, start_utc=when, domain=42,
                                            note=f'{a.name}. Live fused map in {out}. Speed limited in Studio only'))
            rec = Child('recording', 'record', session, a.minutes*60, log=out/'recording.log')
            if not rec.wait_for('Streams present', 25):
                raise SystemExit('The recording did not start\n'+'\n'.join(rec.lines[-5:]))
            begun = joined = time.monotonic()
            if not mapper.wait_for('MAPPING', 30):
                raise SystemExit('The map did not start. Keep SparX completely still and run it again. If it happens '
                                 'twice, ask Claude.\n'+'\n'.join(mapper.lines[-5:]))
            time.sleep(max(0, begun+10-time.monotonic()))
            live_at = shown = time.monotonic()
            progress('live', elapsed=0, recording='on')
            voice.say('The map is live. Drive slowly when it is clear.')
            print('\nWhen you are done: park, let go, disarm, then press Enter here.\n', flush=True)
            warned = lost = False
            recording, parts, trouble, moved = 'on', 0, None, False
            keys = sys.stdin.isatty()
            while True:
                left = begun+a.minutes*60-time.monotonic() if a.minutes else np.inf
                if left < 40 and not warned:
                    warned = True
                    voice.say('Forty seconds left. Park and let go.')
                if mapper.p.poll() is not None and not lost:
                    lost, trouble = True, 'The live map stopped'
                    progress('live', elapsed=elapsed(), recording=recording, reason=trouble)
                    voice.say('The live map stopped. Stop driving.')
                    print('\n'.join(mapper.lines[-5:]), flush=True)
                if not lost and moved != (len(mapper.said('LOST')) > len(mapper.said('PLACED'))):
                    moved = not moved
                    progress('live', elapsed=elapsed(), recording=recording, reason=MOVED if moved else trouble)
                    voice.say(MOVED if moved else 'Found SparX again. The map carries on.')
                if recording == 'on' and rec.p.poll() is not None:
                    full = bool(rec.said('LOW DISK'))
                    if a.minutes and not full:
                        break
                    recording = 'off'
                    if not lost:
                        trouble = 'The disk is almost full, so the recording stopped' if full else 'The recording stopped'
                        progress('live', elapsed=elapsed(), recording=recording, reason=trouble)
                        voice.say(trouble+'. The map carries on.')
                if lost and recording == 'off':
                    break
                if len(rec.said('PART')) != parts:
                    parts, joined = len(rec.said('PART')), time.monotonic()
                if left < 9 or (keys and enter()):
                    break
                if time.monotonic()-shown >= 30:
                    shown = time.monotonic()
                    progress('live', elapsed=elapsed(), recording=recording, reason=MOVED if moved else trouble)
                time.sleep(.2)
            (session/'finishing').touch()  # No new part from here
            saving = True
            progress('saving', elapsed=elapsed(), recording=recording)
            voice.say('Finishing. Hands off for eight seconds.')
            time.sleep(8)
            if len(rec.said('PART')) != parts:
                joined = time.monotonic()-8
            # The recorder rejects anything under 30 s, so an early Enter waits for that.
            if rec.p.poll() is None:
                time.sleep(max(0, joined+33-time.monotonic()))
        except BaseException as e:
            problem = reason(e)
            raise
        finally:
            for s in (signal.SIGHUP, signal.SIGTERM):
                signal.signal(s, signal.SIG_IGN)
            if not saving:
                progress('saving', elapsed=elapsed(), reason=problem)
            if session.exists():
                (session/'stop').touch()
            # Both at once. The map must not wait for the checks on the recording.
            if mapper and mapper.p.poll() is None:
                mapper.p.send_signal(signal.SIGINT)
            made = mapper.finish(450) if mapper else None
            code = rec.finish(300) if rec else None
            for line in mapper.said('ENDED') if mapper else ():
                print('Settled position at the end:', line[6:])
            picture = out/'node/map.png'
            if picture.exists():
                name = f'{a.name} {when[:4]}-{when[4:6]}-{when[6:8]} {when[9:11]}{when[11:13]}'
                try:
                    a.pictures.mkdir(exist_ok=True)
                    shutil.copyfile(picture, a.pictures/(out.name+'.png'))
                    print('Map picture', a.pictures/(out.name+'.png'))
                    shutil.copyfile(out/'node/studio.zip', a.pictures/(out.name+'.zip'))
                except OSError as e:
                    print('The picture could not be copied:', e)
                try:
                    studio_maps.add(out/'node', name, a.studio)
                    print('Added to Studio Maps as', name)
                except (RuntimeError, OSError) as e:
                    print(e, '\nTo add it yourself, use Import ZIP in Studio Maps with', a.pictures/(out.name+'.zip'))
            made = 1 if made == 0 and not picture.exists() else made
            print('Map', 'saved in '+str(out/'node') if made == 0 else 'NOT complete, see '+str(out/'map.log'))
            if made and (out/'node/map.posegraph').exists():
                print('An earlier save of the map is kept in', out/'node')
            good = [line.split(maxsplit=1)[1] for line in rec.said('ACCEPTED')] if rec else []
            parts = [line.split(maxsplit=2)[2] for line in rec.said('PART')] if rec else []
            why = dict(line.split(maxsplit=2)[1:] for line in rec.said('REJECTED')) if rec else {}
            for folder in (str(session), *parts):  # One line for each part
                if folder in good or code == 0:
                    print('Recording saved in', folder)
                else:
                    print('Recording NOT accepted, see', str(out/'recording.log')+(f'. {folder}: {why[folder]}' if folder in why else ''))
            if made:
                failed = [line[7:] for line in mapper.said('FAILED')] if mapper else []
                problem = problem if problem and live_at is None else (failed or ['The live map stopped'])[0]
            elif rec and code:
                problem = 'Part of the recording was not accepted' if good else 'The recording was not accepted'
            else:
                problem = None
            a.told = True
            progress('finished' if made == 0 else 'failed', elapsed=elapsed(), reason=problem)
            voice.say('Finished.' if made == code == 0 else 'Finished, with a problem. Check the screen.')
            voice.close()


def enter():
    """True when Enter was pressed or the terminal has gone."""
    try:
        return select.select([sys.stdin], [], [], 0)[0] and sys.stdin.readline() is not None
    except (OSError, ValueError):
        return True


def lab(a):
    """Feed a recording to the real live node at its real speed. Stamps are moved to now, as they would be live."""
    from field import TYPES, offline
    from experiment import IMU, read_bag
    from replay_slam import isolate
    offline()
    a.out.mkdir(parents=True)
    isolate(a.out)
    records, _ = read_bag(a.bag)
    zero = records[IMU][0][0]
    events = sorted((r, k, i) for k in (IMU, '/scan') for i, (r, _) in enumerate(records[k]) if zero+int(a.begin*1e9) <= r <= zero+int(a.end*1e9))
    rclpy.init(args=[], domain_id=71)
    n = rclpy.create_node('source', enable_rosout=False, start_parameter_services=False)
    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=max(0, end-time.monotonic()))
    child = None
    try:
        pump(1)
        others = [x for x in n.get_node_names() if x != 'source' and not x.startswith(('_ros2cli', 'sparx_console'))]
        if others:
            raise RuntimeError(f'Other nodes on domain 71: {others}')
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pubs = {k: n.create_publisher(v[0], k, static if k == '/tf_static' else RELIABLE) for k, v in TYPES.items()}
        for _, m in records['/tf_static']:
            pubs['/tf_static'].publish(m)
        child = None if a.feed_only else Child('map', 'node', a.out/'node', 1000, 71, *(['--start', a.start] if a.start else []))
        limit = time.monotonic()+60
        while child and not a.start and not child.saw('STARTED'):
            pump(.1)
            if time.monotonic() > limit or child.p.poll() is not None:
                raise RuntimeError('Live node did not start: '+' | '.join(child.lines[-4:]))
        shift, t0 = time.time_ns()-events[0][0], time.monotonic()
        for r, k, i in events:
            pump(t0+(r-events[0][0])*1e-9-time.monotonic())
            m = records[k][i][1]
            m.header.stamp = Time(nanoseconds=stamp_ns(m.header)+shift).to_msg()
            pubs[k].publish(m)
            if child and child.p.poll() is not None:
                raise RuntimeError('Live node stopped early: '+' | '.join(child.lines[-4:]))
        pump(2)
        used = {t: n.count_publishers(t) for t in ('/cmd_vel', '/odom', '/map')}
    finally:
        if child and child.p.poll() is None:
            child.p.send_signal(signal.SIGINT)
        code = child.finish(40) if child else None
        n.destroy_node()
        rclpy.try_shutdown()
    if a.feed_only:
        return
    info = json.loads((a.out/'node/map.json').read_text())
    shadow = json.loads((a.out/'node/shadow.json').read_text())
    info.update(exit_code=code, publishers=used, sent={k: sum(e[1] == k for e in events) for k in (IMU, '/scan')},
                counts=shadow['counts'], restarts=shadow['epochs'], after_scan_ms=shadow['after_scan_ms_p50_p99_max'],
                log=child.lines[-6:])
    save(a.out/'lab.json', info)
    print(json.dumps(info, indent=1, default=float))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    v = sub.add_parser('live')
    v.add_argument('name', type=lambda s: s if re.fullmatch('[A-Za-z0-9-]{1,30}', s) else p.error('Use letters, numbers and dashes'))
    v.add_argument('--power', choices=['psu', 'battery'], required=True)
    v.add_argument('--minutes', type=float, default=10., help='1 to 10, or 0 to run until Enter')
    v.add_argument('--from', dest='start', metavar='MAP', help='continue a saved map: last, or its name')
    v.add_argument('--studio', default='http://127.0.0.1:8765', help='Studio to add the finished map to')
    v.add_argument('--quiet', action='store_true')
    v.add_argument('--pictures', type=Path, default=Path('/mnt/c/Users/leahc/Documents/ChatGPT/SparX/SparX-V3-offline/live-maps'))
    b = sub.add_parser('lab')
    b.add_argument('bag', type=Path)
    b.add_argument('out', type=Path)
    b.add_argument('--end', type=float, default=1e4)
    b.add_argument('--start', type=Path, help='saved map folder to continue')
    b.add_argument('--begin', type=float, default=0., help='s into the recording')
    b.add_argument('--feed-only', action='store_true', help='play the sensors only, to rehearse the live command')
    n = sub.add_parser('node')
    n.add_argument('out', type=Path)
    n.add_argument('seconds', type=float)
    n.add_argument('domain', type=int, choices=[42, 71])
    n.add_argument('--start', type=Path)
    r = sub.add_parser('record')
    r.add_argument('session', type=Path)
    r.add_argument('seconds', type=float)
    for name in ('check', 'store'):  # Used by the two above
        h = sub.add_parser(name)
        h.add_argument('folder', type=Path)
        h.add_argument('--final', action='store_true')
        h.add_argument('--keep', action='store_true')
    a = p.parse_args()
    if a.cmd == 'check':
        check(a.folder)
    elif a.cmd == 'store':
        store(a.folder, a.final, a.keep)
    elif a.cmd == 'node':
        node(a.out, a.seconds, a.domain, a.start)
    elif a.cmd == 'record':
        recorder(a.session, a.seconds)
    else:
        (live if a.cmd == 'live' else lab)(a)


if __name__ == '__main__':
    main()
