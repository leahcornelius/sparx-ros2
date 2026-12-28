"""Add a saved live map to the Maps page of the Studio running on this PC, as Import ZIP does. Changes nothing else.

python3 -B studio_maps.py MAP_FOLDER NAME
"""
import json
from pathlib import Path
import sys
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

STUDIO = 'http://127.0.0.1:8765'


def add(folder, name, studio=STUDIO, environment='Home', level='Ground'):
    """The new map's id in Studio. Raises RuntimeError with a plain reason if it was not added."""
    try:
        with urlopen(studio+'/api/session', timeout=5) as r:
            token = json.load(r)['token']
        q = urlencode(dict(name=name, environment=environment, level=level))
        with urlopen(Request(studio+'/api/maps/import?'+q, data=(Path(folder)/'studio.zip').read_bytes(), headers={
                'Origin': studio, 'X-Sparx-Token': token, 'Content-Type': 'application/zip'}), timeout=20) as r:
            return json.load(r)['id']
    except HTTPError as e:
        raise RuntimeError(f'Studio refused the map: {e.read()[:200].decode(errors="replace")}') from None
    except (URLError, OSError, ValueError, KeyError) as e:
        raise RuntimeError(f'Studio did not answer: {e}') from None


if __name__ == '__main__':
    if len(sys.argv) not in (3, 4):
        raise SystemExit(__doc__)
    print('Added to Studio Maps as', sys.argv[2], add(*sys.argv[1:]))
