"""Check the live ragdoll orbit on both labs. Use --legacy with a pre-provider host."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import time
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'MafiaModLoader/tests/game'))
from mml_game import Game


def wait_for(read, ready, timeout=8):
    end = time.monotonic() + timeout
    while True:
        state = read()
        if ready(state):
            return state
        if time.monotonic() >= end:
            raise AssertionError(state)
        time.sleep(.03)


def case(build, profile, legacy):
    g = Game(build, profile)
    try:
        g.start_freeride(fresh=True)
        assert g.on_foot()
        mods = {m['id']: m for m in g.call('mods.list')}
        if not mods['ragdoll']['loaded']:
            g.call('mod.load', id='ragdoll')
        if not legacy and not mods['kit_rs']['loaded']:
            g.call('mod.load', id='kit_rs')
        actor = g.player()['actor']
        api = 'legacy' if legacy else 'provider'

        def orbit():
            return g.call('ragdoll.camera')

        def captures():
            return [c for c in g.call('input.state')['captures'] if c['by'] == 'ragdoll']

        def selected(owner):
            return wait_for(lambda: g.call('camera.state'), lambda s: s['active_provider'] == owner)

        def start_orbit():
            previous = orbit()['frames']
            g.call('ragdoll.start', actor=actor)
            frame = wait_for(orbit, lambda c: c['api'] == api and c['frames'] > previous)
            if legacy:
                assert g.call('camera.state')['override'] == 'ragdoll'
                assert captures() and all('camera_active' not in c for c in captures())
            else:
                selected('ragdoll')
                wait_for(captures, lambda rows: rows and all(c['camera_active'] for c in rows))
            return frame

        slot = 'ragcam_provider_' + uuid4().hex[:10]
        g.tool('restore', save=slot)
        try:
            start_orbit()
            if not legacy:
                assert g.call('kit_rs.camera_provider', mode='on', priority=20)
                selected('kit_rs')
                blocked = orbit()
                assert blocked['api'] == 'provider' and blocked['following'], blocked
                wait_for(captures, lambda rows: rows and all(not c['camera_active'] for c in rows))
                g.tool('input', steps=[{'action': 'Aim X', 'value': .08, 'ms': 140}])
                assert orbit()['frames'] == blocked['frames']

                assert g.call('kit_rs.camera_provider', mode='off')
                selected('ragdoll')
                wait_for(captures, lambda rows: rows and all(c['camera_active'] for c in rows))
                before = orbit()
                g.tool('input', steps=[{'action': 'Aim X', 'value': .08, 'ms': 140}])
                wait_for(orbit, lambda c: abs(c['yaw'] - before['yaw']) > .2)

                # The recovery blend expires without access to the camera callback.
                assert g.call('kit_rs.camera_provider', mode='on', priority=20)
                selected('kit_rs')
                g.call('ragdoll.drop', actor=actor)
                wait_for(orbit, lambda c: c['api'] == 'none', timeout=12)
                assert not captures()
                assert g.call('kit_rs.camera_provider', mode='off')
                state = selected('none')
                assert all(p['mod'] != 'ragdoll' for p in state['providers']), state
                g.tool('restore', load=slot)
                start_orbit()
            g.tool('restore', load=slot)
            final = wait_for(orbit, lambda c: c['api'] == 'none')
            assert not final['overriding'] and not captures()
            assert not any(r['actor'] == actor for r in g.call('ragdoll.state')['ragdolls'])
        finally:
            if not legacy:
                g.call('kit_rs.camera_provider', mode='off')
            g.tool('restore', delete=slot)
        print(f'{build}: {api} camera passed', flush=True)
    finally:
        if g.tool('game_status')['running']:
            g.tool('game_close')
        g.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy', action='store_true')
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=2) as pool:
        cases = [pool.submit(case, '1.2', 4, args.legacy), pool.submit(case, '1.0', 'Run', args.legacy)]
        for future in cases:
            future.result()
