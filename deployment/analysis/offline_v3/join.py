"""Join two saved live maps into a new one. Offline, from their recordings. Neither original changes.

Finds how the second map sits on the first. If that is not clear, it draws the best few positions and stops. Look at the
picture, then run it again with --pick 1, 2 or 3. Takes about a minute for each five minutes of the second drive, twice over.
"""
import argparse
from datetime import UTC, datetime
import json
from pathlib import Path
import shutil
import subprocess
import sys

import overlap
import studio_maps

HERE = Path(__file__).resolve().parent
DATA = Path.home()/'sparx-data'
MOVED, WORST, TURNED = 6., 15., 3.  # cm median, cm and degrees at worst, that joining may shift the second drive's path


def step(words, args, log):
    print(words, flush=True)
    with log.open('x') as f:
        code = subprocess.run([sys.executable, '-B', *map(str, args)], cwd=HERE, stdout=f, stderr=subprocess.STDOUT).returncode
    if code and 'Other nodes on local domain 71' in log.read_text(errors='replace'):
        raise SystemExit('Another offline map job is running on this PC. Nothing was saved. Run this again when it has finished.')
    if code:
        raise SystemExit(f'That step failed. Its output is in {log}')


def recording(second):
    """The second map's recording. A continued or joined map has another map's frame, so it cannot be the one added."""
    if (second/'node/found.json').exists() or not (second/'node/poses.csv').exists():
        raise SystemExit(f'{second.name} was itself continued or joined. Give it as the first map, not the second.')
    bags = sorted((DATA/'field').glob(second.name.split('-', 1)[0]+'-*/bag'))
    if len(bags) != 1:
        raise SystemExit(f'The recording of {second.name} was not found')
    return bags[0]


def steady(report):
    (m, w), (_, t) = report['moved_cm_median_max'], report['turned_deg_median_max']
    return m <= MOVED and w <= WORST and t <= TURNED


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('first', help='name of the map to join onto, or last')
    p.add_argument('second', help='name of the map to add')
    p.add_argument('name', help='name for the joined map')
    p.add_argument('--pick', type=int, choices=(1, 2, 3), help='use this position from the picture')
    p.add_argument('--no-studio', action='store_true', help='do not add the result to Studio')
    p.add_argument('--pictures', type=Path, default=Path('/mnt/c/Users/leahc/Documents/ChatGPT/SparX/SparX-V3-offline/live-maps'))
    a = p.parse_args()
    if not a.name.isalnum():
        p.error('use letters and numbers only for the name')
    from live_map import saved
    first, second = saved(a.first), saved(a.second).parent
    bag = recording(second)
    stamp = datetime.now(UTC).strftime('%Y%m%dT%H%M%SZ')
    work = DATA/'analysis'/f'join-{stamp}-{a.name}'
    work.mkdir(parents=True)
    print(f'Joining {second.name} onto {first.parent.name}')
    A, B = overlap.load(first), overlap.load(second)
    found = overlap.find(A, B)
    (work/'overlap.json').write_text(json.dumps(found, indent=1))
    if not found.get('choices'):
        raise SystemExit(f"No position found: {found['why']}")
    shown = a.pictures/f'{stamp}-{a.name}-choices.png'
    overlap.picture(A, B, found['choices'], shown)
    if a.pick and a.pick > len(found['choices']):
        raise SystemExit(f"There are only {len(found['choices'])} positions to pick from")
    if not a.pick and not found['sure']:
        print(f"Not sure how they fit: {found['why'].lower()}.\nLook at {shown}\nIf one is right, run this again with --pick and its number.")
        raise SystemExit(3)
    pose = found['choices'][(a.pick or 1)-1]['pose']
    print(f'Second map sits at {pose[0]:.2f}, {pose[1]:.2f} m, turned {pose[2]:.1f} degrees'+(' (picked by you)' if a.pick else ''))
    step('Rebuilding the second drive...', ['keep_graph.py', bag, second, work/'second'], work/'second.log')
    step('Joining...', ['join_maps.py', first, second, bag, work/'second/node/pose.csv', work/'joined', '--pose', *pose], work/'joined.log')
    report = json.loads((work/'joined/report.json').read_text())
    print('Joining shifted the second drive by {:.1f} cm (median), {:.1f} cm and {:.1f} degrees at worst'.format(
        *report['moved_cm_median_max'], report['turned_deg_median_max'][1]))
    if not steady(report):
        raise SystemExit(f'That bends the map too much, so it was not saved. Details are in {work}')
    out = DATA/'live-maps'/f'{stamp}-{a.name}'
    out.mkdir()
    shutil.copytree(work/'joined/node', out/'node')
    (out/'report.json').write_text(json.dumps(dict(report, picked=a.pick, overlap=found), indent=1))
    shutil.copyfile(out/'node/map.png', a.pictures/f'{out.name}.png')
    shutil.copyfile(out/'node/studio.zip', a.pictures/f'{out.name}.zip')
    print('Saved', out)
    if not a.no_studio:
        title = f"{a.name} {datetime.now(UTC):%Y-%m-%d} joined"
        try:
            studio_maps.add(out/'node', title)
            print(f'Added to Studio Maps as "{title}"')
        except RuntimeError as e:
            print(f'{e}\nImport {a.pictures/out.name}.zip in Studio instead.')


if __name__ == '__main__':
    main()
