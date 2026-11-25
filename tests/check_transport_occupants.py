"""Exercise the native transport death paths in a running city freeride lab.

Run python tests/check_transport_occupants.py 1.2 (or 1.0) with ragdoll loaded.
This kills four native occupants in the selected lab. The player can stay still.
"""
import math
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'MafiaModLoader/tests/game'))
from mml_game import Game


def check(game):
    state = game.call('game')
    assert state['mission_state'] == 'running'
    assert game.call('ragdoll.state')['enabled']
    v12 = state['build'] == '1.2'

    def read(at, size):
        return bytes.fromhex(game.call('mem.read', addr=hex(at), size=size)['hex'])

    def word(at):
        return struct.unpack('<I', read(at, 4))[0]

    def roster(at):
        begin, end = struct.unpack('<II', read(at, 8))
        assert 0 <= end - begin <= 4096
        return [p for (p,) in struct.iter_unpack('<I', read(begin, end - begin))] if end > begin else []

    def drawn_poses(expected):
        deadline = time.monotonic() + 12
        occupants = {}
        while time.monotonic() < deadline:
            occupants = {int(o['model'], 16): o for o in game.call('ragdoll.state')['occupants']}
            if all(m in occupants and occupants[m]['age'] >= 3 and
                   0 <= occupants[m]['drawn_neck_error'] < .15 for m in expected.values()):
                break
            time.sleep(.1)
        for role, model in expected.items():
            assert model in occupants, (role, hex(model), [hex(m) for m in occupants])
            body = occupants[model]
            assert body['age'] >= 3 and all(math.isfinite(v) for v in body['head'] + body['pelvis']), body
            assert body['kind'] == ('rail_passenger' if role.endswith('passenger') else role), body
            assert body['carriage'] == int(role == 'train_passenger'), body
            assert 0 <= body['drawn_neck_error'] < .15, body
            print(game.build, role, body['age'], body['drawn_neck_error'])
        return occupants

    seq = game.call('events.since', limit=1)['latest']
    targets = {}
    player = game.player()['pos']
    traffic = []
    for record in roster(0x63D848 if v12 else 0x6561A0):
        if not record or not read(record, 1)[0]:
            continue
        car, model = word(record + 12), word(record + 28)
        if not car or not model or read(car + (0x2131 if v12 else 0x2071), 1)[0]:
            continue
        traffic.append((math.dist(player, struct.unpack('<3f', read(car + 0x24, 12))), record, car, model))
    for _, record, car, model in sorted(traffic):
        # The traffic manager can retire a car while the bridge samples the roster.
        if not read(record, 1)[0] or word(record + 12) != car or word(record + 28) != model:
            continue
        params = dict(at=hex(0x4BADD0 if v12 else 0x506C00), conv='fastcall', ret='void')
        # Hitting the vehicle frame is not a kill of the occupant.
        game.call('native.call', **params, args=[car, word(car + 0x68)])
        assert not any(int(o['model'], 16) == model for o in game.call('ragdoll.state')['occupants'])
        game.call('native.call', **params, args=[car, model])
        assert read(car + (0x2131 if v12 else 0x2071), 1)[0]
        targets['traffic_driver'] = model
        break

    assert 'traffic_driver' in targets, 'no eligible traffic driver'
    # Observe the road model in its own view while it is present. The other
    # transport roles can be far outside this car's camera and stream radius.
    game.call('camera.set', follow=hex(car), eye=[3, 2, -5], at=[0, .5, 0])
    try:
        drawn_poses({'traffic_driver': targets['traffic_driver']})
    finally:
        game.call('camera.release')

    rails = sorted((a for a in game.call('actors') if a['type'] == 8),
                   key=lambda a: math.dist(a['pos'], player))
    for rail in rails:
        actor = int(rail['actor'], 16)
        for person in roster(actor + 0x254):
            state, model = struct.unpack('<II', read(person, 8))
            if state not in (9, 19) or not model:
                continue
            carriage = word(person + 24)
            if person == actor + 0x2B0:
                role = 'rail_driver'
            elif not word(actor + 0x1A8):
                role = 'tram_passenger'
            elif carriage == 1:
                role = 'train_passenger'
            else:
                continue
            if role in targets:
                continue
            game.call('native.call', at=hex(0x484230 if v12 else 0x4D5160), conv='thiscall',
                      this=person, args=[actor], ret='void')
            targets[role] = model
        if len(targets) == 4:
            break
    assert len(targets) == 4, targets

    events = game.call('events.since', seq=seq, types='TRANSPORT_OCCUPANT_KILL')['events']
    events = {int(e['data']['model'], 16): e['data'] for e in events}
    for role, model in targets.items():
        event = events[model]
        assert event['kind'] == ('road' if role == 'traffic_driver' else 'rail'), event
        assert event['driver'] == role.endswith('driver'), event
        assert event['carriage'] == int(role == 'train_passenger'), event

    # Keep observing past the native death clip. Its terminal states differ for
    # passengers and the driver. Ask for a post-draw bone sample at each poll.
    occupants = drawn_poses({role: model for role, model in targets.items() if role != 'traffic_driver'})

    def float_bits(value):
        return struct.unpack('<I', struct.pack('<f', value))[0]

    engine = word(int(game.call('game')['mission'], 16) + 0x24)
    shooter = int(game.call('game')['player'], 16)
    seq = game.call('events.since', limit=1)['latest']
    rider = occupants[targets['rail_driver']]
    carrier = int(rider['carrier'], 16)
    above = [rider['head'][0], rider['head'][1] + 10, rider['head'][2]]
    def vector(values):
        return {'buf': 12, 'hex': struct.pack('<3f', *values).hex()}
    # Invoke the railway's native response on a segment that misses its occupants.
    hit_at = 0x490B40 if v12 else 0x4E1D90
    for _ in range(2):
        game.call('native.call', at=hex(hit_at), conv='thiscall', this=carrier, ret='int',
                  args=[0, vector([0, 1, 0]), vector(above), vector(above), float_bits(1), shooter, 0, 0])
    shots = [event['data'] for event in game.call('events.since', seq=seq, types='TRANSPORT_SHOT')['events']]
    assert len(shots) == 2 and shots[0]['shot_id'] < shots[1]['shot_id'], shots
    assert all(s['kind'] == 'rail' and int(s['carrier'], 16) == carrier and not s['human_hit'] and
               'model' not in s for s in shots), shots

    def fire(origin, direction):
        game.call('native.call', at=hex(0x5A84A0 if v12 else 0x5E3DF0), conv='thiscall',
                  this=engine, ret='uint', args=[shooter, *map(float_bits, origin),
                  *(float_bits(v * 160) for v in direction), float_bits(28), 0, 0, 1])
        time.sleep(.32)
        return game.call('ragdoll.state')

    scale = game.call('state.time')['scale']
    try:
        game.call('state.time', scale=.15)
        for role, model in targets.items():
            if role == 'traffic_driver':
                continue
            for through_floor in (True, False):
                before = game.call('ragdoll.state')
                rider = next(o for o in before['occupants'] if int(o['model'], 16) == model)
                carrier = int(rider['carrier'], 16)
                frame = word(word(carrier + 0xC4)) if rider['carriage'] else word(carrier + 0x68)
                address = game.call('native.call', at=hex(0x47ACD0 if v12 else 0x4F46C0),
                                    conv='fastcall', args=[frame], ret='uint')['ret']
                world = struct.unpack('<16f', read(address, 64))
                head = rider['head']
                local = [v - w for v, w in zip(head, world[12:15])]
                if through_floor:
                    direction = world[4:7]
                    distance = sum(v * w for v, w in zip(local, direction)) + .3
                else:
                    side = 1 if sum(v * w for v, w in zip(local, world[:3])) > 0 else -1
                    direction = [side * v for v in world[:3]]
                    distance = .42
                after = fire([v - distance * d for v, d in zip(head, direction)], direction)
                impacts = after['corpse_hits'] - before['corpse_hits']
                hit = after['last_bullet']
                # A ray rejected by this carriage can still reach another native body.
                reached_target = bool(impacts and hit and int(hit['actor'], 16) == model)
                assert reached_target == (not through_floor), (role, through_floor, hex(model), impacts, hit)
                if reached_target:
                    assert impacts == 1 and hit['part'] >= 0 and hit['local_dv'] > 0, hit
                    print(game.build, role, 'floor blocked, exposed hit', hit['part'], hit['local_dv'])
    finally:
        game.call('state.time', scale=scale)


if __name__ == '__main__':
    if sys.argv[1:] not in (['1.0'], ['1.2']):
        raise SystemExit('Pass one configured lab build (1.0 or 1.2).')
    lab = Game(sys.argv[1])
    try:
        check(lab)
    finally:
        lab.close()
