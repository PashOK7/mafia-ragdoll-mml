"""Verify an aimed drop on a sleeping ragdoll and native proxy ownership in a fresh lab."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'MafiaModLoader/tests/game'))
from mml_game import Game


def check(g):
    def wait(read):
        for _ in range(90):
            value = read()
            if value:
                return value
            g.sleep(100)
        raise AssertionError(read.__name__)

    def loaded(name):
        return any(m['id'] == name and m['loaded'] for m in g.call('mods.list'))

    probe = 'sdk_interop_probe'
    for name in ('ragdoll', probe):
        if not loaded(name):
            g.call('mod.load', id=name)
            g.later('mod.unload', id=name)
    assert g.on_foot()
    x, y, z = g.pos('player')
    actor = g.spawn_human('pol12', [x + 3, y + .025, z + 1])

    def proxies():
        shapes = g.call('world.shapes', at=[x + 3, y, z + 1], radius=3, limit=500)['shapes']
        return [s for s in shapes if s.get('actor', '').lower() == actor.lower() and s['kind'] == 'moving sphere']

    def resting():
        return next((r for r in g.call('ragdoll.state')['ragdolls']
                     if r['actor'] == actor and r['sleeping'] and r['age'] > 1.2), None)

    wait(proxies)
    g.call('human.hit', actor=actor, type=0, damage=1000, dir=[0, 0, 0])
    body = wait(resting)
    assert body['contact_geometry'] == 'anatomical' and not proxies(), body
    thrower = g.spawn_human('Paulie', [x + 1, y, z + 4])
    stock = {d['id'] for d in g.call('items.dropped')['items']}
    item = next(i['id'] for i in g.call('world.items', query='colt')['items'] if i['kind'] == 'firearm')
    g.call('world.give', actor=thrower, item=item, loaded=3, reserve=7)
    g.tool('script', code=f'human_throwitem 0, {item}', act={'0': thrower})

    def physical():
        return next((d for d in g.call('ragdoll.dropped_items') if d['body'] and d['id'] not in stock), None)

    drop = wait(physical)

    def drive(op, **params):
        result = g.call(probe + '.dropped_item', id=drop['id'], op=op, **params)
        assert result['ok'], result

    drive('grab')
    cx, cy, cz = wait(resting)['chest']
    drive('pose', pos=[cx, cy + .45, cz])
    g.sleep(150)
    before = physical()['ragdoll_contacts']
    assert resting()['body_serial'] == body['body_serial']
    drive('release', velocity=[0, -1.2, 0])

    def contact():
        return physical()['ragdoll_contacts'] - before > 0

    wait(contact)
    assert not g.call('ragdoll.model_physics')['last_solid_failure']
    g.call('mod.unload', id='ragdoll')
    try:
        assert not loaded('ragdoll')
        wait(proxies)
    finally:
        g.call('mod.load', id='ragdoll')
    assert loaded('ragdoll')
    print(g.build, 'resting body contact and proxy restoration passed', flush=True)


if __name__ == '__main__':
    build = sys.argv[1]
    game = Game(build, {'1.0': 'Run', '1.2': 4}[build])
    try:
        game.start_freeride(fresh=True)
        check(game)
    finally:
        game.cleanup()
        game.close()
