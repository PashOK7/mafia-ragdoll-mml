"""Replay a native car impact and summarize the frame costs around it."""
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'MafiaModLoader/tests/game'))
from mml_game import Game


def percentile(values, fraction):
    values = sorted(values)
    return round(values[int((len(values) - 1) * fraction)], 3)


def summarize(columns):
    valid = [i for i, flags in enumerate(columns['flags']) if not flags & 9]
    return {field: {'p95': percentile([columns[field][i] for i in valid], .95),
                    'max': percentile([columns[field][i] for i in valid], 1)}
            for field in ('wall_ms', 'cpu_ms')}


def run(game, crowd=False):
    def ground(x, z):
        floor = game.call('world.ground', at=[x, 0, z])
        assert floor['hit'], floor
        return floor['height']

    if crowd:
        x, z = -1820.5, 249.1
        model, direction, velocity = 'Manta Prototype', [1, 0, 0], [24, 0, 0]
        targets = [('civil15', x + 5.2, z - .25, 100),
                   ('freegang01', x + 6.4, z + .35, 1),
                   ('civil19', x + 8.0, z - .2, 100)]
    else:
        x, z = -1981, 75
        model, direction, velocity = 'Bolt-Thrower', [0, 0, 1], [0, 0, 15]
        targets = [('civil15', x + .42, z + 6., 1)]
    car = game.tool('spawn', car=model, at=[x, ground(x, z) + .23, z], dir=direction)['actor']
    game.call('world.seat', actor='player', car=car, seat=0)
    people = set()
    for model, x, z, health in targets:
        person = game.spawn_human(model, [x, ground(x, z) + .03, z])
        people.add(person)
        game.call('human.health', actor=person, set=health)
    game.sleep(1300)
    mark = game.call('prof.mark', label='road impact', settle=0)
    game.call('vehicle.body', car=car, velocity=velocity)
    game.tool('input', no_wait=True, steps=[{'action':'Accelerate', 'ms':2400}])
    deadline = time.monotonic() + 6
    struck = set()
    while time.monotonic() < deadline:
        state = game.call('ragdoll.state')
        struck.update(body['actor'] for body in state['ragdolls'] if body['vehicle_impact'])
        if people <= struck:
            break
        time.sleep(.025)
    assert people <= struck, (people, struck, game.call('car'))
    game.sleep(1100)
    sample = game.call('prof.frames', since=mark['seq'], limit=1000)
    assert sample['count'] >= 20, sample['count']
    timing = summarize(sample['frames'])
    print(json.dumps({'build': game.build, 'vehicle_impact': True, 'targets': len(people),
                      'frames': sample['count'], 'timing': timing}, sort_keys=True), flush=True)


if __name__ == '__main__':
    build = sys.argv[1]
    game = Game(build, {'1.0': 'Run', '1.2': 4}[build])
    try:
        game.start_freeride(kind='city')
        if not any(mod['loaded'] for mod in game.call('mods.list') if mod['id'] == 'ragdoll'):
            assert game.call('mod.load', id='ragdoll')['loaded']
            game.later('mod.unload', id='ragdoll')
        run(game, crowd='--crowd' in sys.argv[2:])
    finally:
        game.cleanup()
        game.close()
