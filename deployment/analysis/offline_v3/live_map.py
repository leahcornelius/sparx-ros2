"""Live fused map, shown in Studio, with a recording made at the same time. Never sends a drive command.

live    What the owner runs, through map.sh. Checks the robot, then starts the fused odometry, the map builder and
        the recorder, and speaks prompts. Press Enter to finish.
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

from experiment import save, stamp_ns
from shadow_odom import BASE, RELIABLE, Shadow

HERE = Path(__file__).resolve().parent
DATA = Path.home()/'sparx-data'
CONFIG = DATA/'analysis/v3-slam/precision.yaml'
SLAM = Path('/opt/ros/jazzy/lib/slam_toolbox/sync_slam_toolbox_node')
PREFIX = '/sparx/fusion'
MAX_TURN = 20.  # deg/s
# RF2O takes sweeps best effort. Sent whole between programs on this PC, every one was lost in rehearsal and RF2O
# never answered. Small packets arrive. Added to the shell's settings, which otherwise stay as they are.
PACKETS = ('<CycloneDDS><Domain><General><MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1152B</FragmentSize>'
           '</General></Domain></CycloneDDS>')
OTHERS = re.compile('slam_toolbox|cartographer|rtabmap|rf2o|laserodometry|sparx_fusion')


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
        self.turning, self.scans = deque(maxlen=400), OrderedDict()
        self.slam, self.active, self.said = None, False, False
        self.grid, self.grids, self.used, self.skipped, self.correction, self.last = None, 0, 0, 0, None, None
        self.foreign = set()
        self.recent = deque(maxlen=20)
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
        save(self.out/'found.json', dict(map=str(self.begin), **seen))
        x, y, a = self.place
        text = f"{x:.2f} m, {y:.2f} m, {np.degrees(a):.0f} degrees. {seen['fit']:.0%} of the laser view fits, next best place {seen['next_best']:.0%}"
        if not seen['sure']:
            raise RuntimeError('SparX could not tell where they are on that map. Best guess '+text)
        print('FOUND', text, flush=True)

    def serialize(self):
        """The map builder's own file, needed to continue this map later."""
        answer = self.store.call_async(SerializePoseGraph.Request(filename=str(self.out/'map')))
        if not self.spin(15, answer.done) or answer.result().result != 0 or not all(
                (self.out/n).is_file() and (self.out/n).stat().st_size for n in ('map.posegraph', 'map.data')):
            raise RuntimeError('The map picture is saved, but not the file needed to continue the map')

    def start_slam(self):
        params = yaml.safe_load(CONFIG.read_text())['slam_toolbox']['ros__parameters']
        if params.get('map_file_name') or params['mode'] != 'mapping':
            raise ValueError('Only a fresh map is supported')
        params.update(use_sim_time=False, use_lifecycle_manager=False, enable_interactive_mode=False, base_frame=BASE,
                      odom_frame='odom', map_frame='map', restamp_tf=True, scan_topic=PREFIX+'/scan_map')
        if self.begin:
            params.update(map_file_name=str(self.begin/'map'), map_start_pose=list(self.place))
        # Restamped, or map to odom goes stale while turning sweeps are left out and Studio hides the map.
        file = self.out/'slam.yaml'
        file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        self.log = (self.out/'slam.log').open('x')
        self.slam = subprocess.Popen([str(SLAM), '--ros-args', '--params-file', str(file), '-r', '__node:=slam_toolbox',
                                      '-r', '/tf_static:='+PREFIX+'/tf_static'],
                                     stdout=self.log, stderr=subprocess.STDOUT)
        if not self.spin(15, self.change.service_is_ready):
            raise RuntimeError('The map builder did not start')
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            answer = self.change.call_async(ChangeState.Request(transition=Transition(id=step)))
            if not self.spin(15, answer.done) or not answer.result().success:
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

    def publish(self, o):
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
        if rate and np.median(rate) < MAX_TURN:
            self.mapper.publish(scan)
            self.used += 1
        else:
            self.skipped += 1
        if not self.said:
            self.said = True
            print('MAPPING', flush=True)

    def heartbeat(self):
        super().heartbeat()
        if self.slam is not None and self.slam.poll() is not None:
            self.error = self.error or f'The map builder stopped with code {self.slam.returncode}'

    def close(self):
        if self.slam is not None and self.slam.poll() is None:
            self.slam.send_signal(signal.SIGINT)
            try:
                self.slam.wait(6)
            except subprocess.TimeoutExpired:
                self.slam.kill()
                self.slam.wait()
        super().close()
        end = None
        if self.last and self.correction:
            (x, y, a), (px, py, b) = self.correction, self.last
            end = [x+np.cos(a)*px-np.sin(a)*py, y+np.sin(a)*px+np.cos(a)*py, np.degrees(a+b)]
        if end:
            print(f'ENDED {end[0]:.2f} m, {end[1]:.2f} m, {(end[2]+180) % 360-180:.0f} degrees', flush=True)
        save(self.out/'map.json', dict(error=self.error, grids=self.grids, sweeps_mapped=self.used,
                                       sweeps_left_out_turning=self.skipped, end_on_map_m_deg=end, max_turn_deg_s=MAX_TURN))
        if self.grid is not None:
            keep(self.grid, end, self.out, self.place)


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


def node(out, seconds, domain, start=None):
    if os.environ.get('ROS_DOMAIN_ID') != str(domain):
        raise SystemExit('Wrong ROS domain')
    out.mkdir(parents=True)
    # ROS must outlive Ctrl+C, so the map can still be saved.
    done = threading.Event()
    rclpy.init(args=[], domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: done.set())
    n = LiveMap(out, start)
    try:
        n.alone()
        n.start_rf2o()
        if start:
            n.find()
        n.start_slam()
        print('STARTED', flush=True)
        n.spin(seconds, done.is_set)
        if n.grid is not None and not n.error:
            n.serialize()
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


def recorder(session, seconds):
    """field.py's passive recorder and its acceptance checks, stopped early by a file."""
    import field
    flag = session/'stop'
    got, elapsed, monitor = field.collect(session, seconds, int(os.environ['ROS_DOMAIN_ID']), stop=flag.exists)
    if got is None or elapsed < 30:
        raise SystemExit('Too short to use')
    field.inspect(session/'bag', session)
    if monitor.failed:
        raise SystemExit('A sensor went silent for over a second')
    print('RECORDED', session/'bag', flush=True)


class Child:
    """A program in its own session, so Ctrl+C reaches this one first and each stops in order."""
    def __init__(self, name, *args, **settings):
        self.name, self.lines = name, []
        self.p = subprocess.Popen([sys.executable, '-B', __file__, *map(str, args)], cwd=HERE, stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                                  env=dict(os.environ, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1', **settings))
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()

    def read(self):
        for line in self.p.stdout:
            self.lines.append(line.rstrip())

    def saw(self, word):
        return any(s.startswith(word) for s in list(self.lines))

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
        return self.p.returncode


def saved(name):
    """Folder of the newest saved map that can be continued, or the newest one with that name."""
    found = [p.parent for p in sorted((DATA/'live-maps').glob('*/node/map.posegraph'))
             if name == 'last' or p.parent.parent.name.split('-', 1)[1] == name]
    if not found:
        raise SystemExit(f'No saved map called {name} that can be continued')
    return found[-1]


def live(a):
    import guide
    import run_test
    import studio_maps
    guide.live_check(SimpleNamespace(step='map-drive', power=a.power, ready='limited', live42=True), os.environ)
    if not 1 <= a.minutes <= 10:
        raise SystemExit('Choose 1 to 10 minutes')
    found = run_test.ready(600)
    if found:
        raise SystemExit('NOT READY\n'+'\n'.join(found))
    start = saved(a.start) if a.start else None
    if start:
        print('Continuing', start.parent.name, 'as a new copy. The original is not changed.')
    when = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out = DATA/'live-maps'/f'{when}-{a.name}'
    session = DATA/'field'/f'{when}-{a.power}-drive'
    with guide.exclusive():
        out.mkdir(parents=True)
        voice, mapper, rec = run_test.Voice(a.quiet), None, None
        try:
            voice.say('Starting. Hands off, do not drive yet.')
            mapper = Child('map', 'node', out/'node', a.minutes*60+180, os.environ['ROS_DOMAIN_ID'], *(['--start', start] if start else []),
                           CYCLONEDDS_URI=','.join(filter(None, [os.environ.get('CYCLONEDDS_URI'), PACKETS])))
            if not mapper.wait_for('STARTED', 60):
                raise SystemExit('The live map did not start\n'+'\n'.join(mapper.lines[-5:]))
            for line in mapper.lines:
                if line.startswith('FOUND'):
                    print('First look: SparX is at', line[6:], flush=True)
            session.mkdir(parents=True)
            save(session/'trial.json', dict(trial='drive', power=a.power, seconds=a.minutes*60, start_utc=when, domain=42,
                                            note=f'{a.name}. Live fused map in {out}. Speed limited in Studio only'))
            rec = Child('recording', 'record', session, a.minutes*60)
            if not rec.wait_for('Streams present', 25):
                raise SystemExit('The recording did not start\n'+'\n'.join(rec.lines[-5:]))
            begun = time.monotonic()
            if not mapper.wait_for('MAPPING', 30):
                raise SystemExit('The map did not start. Keep SparX completely still and run it again. If it happens '
                                 'twice, ask Claude.\n'+'\n'.join(mapper.lines[-5:]))
            time.sleep(max(0, begun+10-time.monotonic()))
            voice.say('The map is live. Drive slowly when it is clear.')
            print('\nWhen you are done: park, let go, disarm, then press Enter here.\n', flush=True)
            warned = lost = False
            keys = sys.stdin.isatty()
            while rec.p.poll() is None:
                left = begun+a.minutes*60-time.monotonic()
                if left < 40 and not warned:
                    warned = True
                    voice.say('Forty seconds left. Park and let go.')
                if mapper.p.poll() is not None and not lost:
                    lost = True
                    voice.say('The live map stopped. Stop driving.')
                    print('\n'.join(mapper.lines[-5:]), flush=True)
                if left < 9 or (keys and select.select([sys.stdin], [], [], 0)[0] and sys.stdin.readline() is not None):
                    break
                time.sleep(.2)
            voice.say('Finishing. Hands off for eight seconds.')
            # The recorder rejects anything under 30 s, so an early Enter waits for that.
            time.sleep(max(8, begun+33-time.monotonic()))
        finally:
            if session.exists():
                (session/'stop').touch()
            code = rec.finish(120) if rec else None
            if mapper and mapper.p.poll() is None:
                mapper.p.send_signal(signal.SIGINT)
            made = mapper.finish(40) if mapper else None
            for line in mapper.lines if mapper else ():
                if line.startswith('ENDED'):
                    print('Settled position at the end:', line[6:])
            for c in (mapper, rec):
                if c:
                    (out/(c.name+'.log')).write_text('\n'.join(c.lines)+'\n')
            picture = out/'node/map.png'
            if picture.exists():
                a.pictures.mkdir(exist_ok=True)
                shutil.copyfile(picture, a.pictures/(out.name+'.png'))
                print('Map picture', a.pictures/(out.name+'.png'))
                shutil.copyfile(out/'node/studio.zip', a.pictures/(out.name+'.zip'))
                try:
                    studio_maps.add(out/'node', f'{a.name} {when[:4]}-{when[4:6]}-{when[6:8]} {when[9:11]}{when[11:13]}', a.studio)
                    print('Added to Studio Maps as', f'{a.name} {when[:4]}-{when[4:6]}-{when[6:8]} {when[9:11]}{when[11:13]}')
                except RuntimeError as e:
                    print(e, '\nTo add it yourself, use Import ZIP in Studio Maps with', a.pictures/(out.name+'.zip'))
            made = 1 if made == 0 and not picture.exists() else made
            print('Map', 'saved in '+str(out/'node') if made == 0 else 'NOT complete, see '+str(out/'map.log'))
            print('Recording', 'saved in '+str(session) if code == 0 else 'NOT accepted, see '+str(out/'recording.log'))
            voice.say('Finished.' if made == code == 0 else 'Finished, with a problem. Check the screen.')
            voice.close()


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
    v.add_argument('--minutes', type=float, default=10.)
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
    a = p.parse_args()
    if a.cmd == 'node':
        node(a.out, a.seconds, a.domain, a.start)
    elif a.cmd == 'record':
        recorder(a.session, a.seconds)
    else:
        (live if a.cmd == 'live' else lab)(a)


if __name__ == '__main__':
    main()
