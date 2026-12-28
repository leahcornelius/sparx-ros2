"""Live map rules that need no sensors."""
from types import SimpleNamespace

import numpy as np
import pytest

import live_map as m
import map_spin


def test_other_odometry_and_mapping_nodes_are_recognised():
    for name in ('slam_toolbox', 'CLaserOdometry2DNode', 'rf2o_laser_odometry', 'sparx_fusion_shadow', 'cartographer_node'):
        assert m.OTHERS.search(name.lower().replace('_node', '')), name
    for name in ('sparx_console', 'sllidar_node', 'camera', 'robot_state_publisher', 'sparx_monitor_sparxpi4_lidar'):
        assert not m.OTHERS.search(name.lower().replace('_node', '')), name


def test_saved_map_is_the_right_way_up(tmp_path):
    grid = np.full((3, 4), -1, np.int8)
    grid[0, 0], grid[2, 3], grid[1, 1] = 100, 0, 50
    info = SimpleNamespace(height=3, width=4, resolution=.05,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-1., y=-2.)))
    m.keep(SimpleNamespace(data=grid.ravel(), info=info), [0, 0, 0], tmp_path)
    head, size, top, pixels = (tmp_path/'map.pgm').read_bytes().split(b'\n', 3)
    image = np.frombuffer(pixels, np.uint8).reshape(3, 4)
    assert (head, size, top) == (b'P5', b'4 3', b'255')
    assert image[2, 0] == 0 and image[0, 3] == 254 and image[1, 1] == 205  # wall, free, unknown
    assert m.yaml.safe_load((tmp_path/'map.yaml').read_text())['origin'] == [-1., -2., 0.]


@pytest.mark.parametrize('turn', [-60., 60.])
def test_unsmear_restores_a_square_room(turn):
    """A C1 sweep of a square room taken while turning, last reading first."""
    n, w = 720, np.radians(turn)
    inc = 2*np.pi/(n-1)
    angle, after = -np.pi+np.arange(n)*inc, (n-1-np.arange(n))*.1/(n-1)
    room = lambda a: 2/np.maximum(abs(np.cos(a)), abs(np.sin(a)))
    scan = SimpleNamespace(ranges=room(angle+w*after), angle_min=-np.pi, angle_increment=inc, time_increment=.1/(n-1))
    still = SimpleNamespace(transform=SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                                                      translation=SimpleNamespace(x=0, y=0)))
    poses = [(int(i*1e8), 0., 0., w*i*.1) for i in range(2)]
    def error(order):
        r = np.array(map_spin.unsmear([scan, scan], poses, still, order)[0].ranges)
        ok = np.isfinite(r)
        return np.median(abs(r-room(angle))[ok])
    assert error(-1) < .01 < error(1)


def room():
    grid = np.zeros((60, 90), np.int8)
    grid[[0, -1]] = grid[:, [0, -1]] = 100
    grid[20:26, 30:40] = grid[45:, 70:74] = 100
    return grid


def seen_from(grid, x, y, yaw, res=.05):
    a = np.arange(0, 2*np.pi, np.pi/180)
    r = np.arange(0, 6, .01)
    px, py = x+np.outer(np.cos(a+yaw), r), y+np.outer(np.sin(a+yaw), r)
    hit = grid[np.clip((py/res).astype(int), 0, 59), np.clip((px/res).astype(int), 0, 89)] == 100
    d = r[hit.argmax(axis=1)]
    return np.c_[d*np.cos(a), d*np.sin(a)]


def test_finds_its_place_with_no_guess_and_admits_when_it_cannot():
    import locate
    grid = room()
    got = locate.Finder(grid, .05, [0, 0]).find(seen_from(grid, 3.1, 1.9, 2.))
    assert got['sure'] and np.allclose(got['pose'], [3.1, 1.9, 2.], atol=.06)
    plain = np.zeros((60, 90), np.int8)
    plain[[0, -1]] = plain[:, [0, -1]] = 100  # looks the same from the opposite corner
    assert not locate.Finder(plain, .05, [0, 0]).find(seen_from(plain, 3.1, 1.9, 2.))['sure']


def test_continue_picks_the_newest_map_that_has_its_graph(tmp_path, monkeypatch):
    monkeypatch.setattr(m, 'DATA', tmp_path)
    for n, graph in (('20261228T1Z-Room02', 1), ('20261228T2Z-Hall', 1), ('20261228T3Z-Hall', 0)):
        (tmp_path/'live-maps'/n/'node').mkdir(parents=True)
        if graph:
            (tmp_path/'live-maps'/n/'node/map.posegraph').touch()
    assert m.saved('last').parent.name == '20261228T2Z-Hall'
    assert m.saved('Room02').parent.name == '20261228T1Z-Room02'
    with pytest.raises(SystemExit):
        m.saved('Kitchen')


def test_studio_problem_is_reported_not_fatal(tmp_path):
    import studio_maps
    with pytest.raises(RuntimeError, match='did not answer'):
        studio_maps.add(tmp_path, 'Room', 'http://127.0.0.1:9')
