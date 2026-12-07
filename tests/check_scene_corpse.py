"""Verify the placed corpse near TruckB in mise09-prejimka on each retail build."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'MafiaModLoader/tests/game'))
from mml_game import Game, dist


MODEL = 'Enemy13C2'


def fire_at(game, position, direction):
    state = game.call('game')
    engine_pointer = hex(int(state['mission'], 16) + 0x24)
    memory = game.call('mem.read', addr=engine_pointer, size=4)
    game_engine = int.from_bytes(bytes.fromhex(memory['hex']), 'little')
    start = [p - .35 * d for p, d in zip(position, direction)]
    vector = [160 * d for d in direction]
    shot_site = {'1.0': '0x5E3DF0', '1.2': '0x5A84A0'}[game.build]
    result = game.call('native.call', at=shot_site, conv='thiscall', this=game_engine, ret='uint',
                       args=[int(state['player'], 16), *({'float': x} for x in start + vector + [100]), 0, 0, 1])
    assert result['stack']['ok'], result


def check(game):
    assert game.call('game')['mission_name'].lower() == 'mise09-prejimka'
    game.tool('teleport', actor='player', to=[10.81, -.125, 16.86])
    placed = game.call('world.near', type=1, radius=8)['actors']
    actor = next(item['actor'] for item in placed if item['name'] == MODEL)
    assert all(item['actor'] != actor for item in game.call('humans.list')['humans'])

    def body():
        return next((body for body in game.call('ragdoll.state')['ragdolls'] if body['actor'] == actor), None)

    def visibility(on):
        game.tool('script', code=f'findframe 0, "{MODEL}"\nfrm_seton 0, {int(on)}\nend')

    def frame_position(name=MODEL):
        return next(frame['pos'] for frame in game.call('frames.find', name=name)['found']
                    if frame['name'] == name)

    def move_script_frame(position):
        game.tool('script', code=f'findframe 0, "{MODEL}"\nfrm_setpos 0, 0\nend',
                  flt={str(i): n for i, n in enumerate(position)})

    visibility(False)
    game.sleep(650)
    assert body() is None, body()
    authored = frame_position()
    visibility(True)
    game.sleep(2500)
    settled = body()
    assert settled and settled['scene_corpse'], settled
    if 'model_geometry' in settled:
        assert settled['model_geometry'], settled
    drawn_chest = frame_position(f'{MODEL}.back3')
    visits = game.call('ragdoll.state')['corpse_hits']
    fire_at(game, settled['chest'], [.8, -.6, 0])
    game.sleep(230)
    state = game.call('ragdoll.state')
    moved = body()
    assert moved and moved['body_serial'] == settled['body_serial'], moved
    assert state['corpse_hits'] == visits + 1 and state['last_bullet']['actor'] == actor, state['last_bullet']
    assert dist(moved['chest'], settled['chest']) > .01, (settled, moved)
    assert dist(frame_position(f'{MODEL}.back3'), drawn_chest) > .005, drawn_chest

    visibility(False)
    game.sleep(650)
    assert body() is None, body()
    assert dist(frame_position(), authored) < .003, (frame_position(), authored)
    visibility(True)
    game.sleep(1250)
    visible = body()
    assert visible and visible['scene_corpse'] and visible['body_serial'] != settled['body_serial'], visible

    root = frame_position()
    scripted = [root[0] + .25, root[1], root[2]]
    move_script_frame(scripted)
    game.sleep(1350)
    assert body() is None, body()
    assert dist(frame_position(), scripted) < .003, (frame_position(), scripted)
    visibility(False)
    game.sleep(650)
    move_script_frame(authored)
    visibility(True)
    game.sleep(1250)
    revealed = body()
    assert revealed and revealed['body_serial'] != visible['body_serial'], revealed
    assert game.call('mod.reload', id='ragdoll')['loaded']
    game.sleep(1500)
    assert (body() or {}).get('scene_corpse'), body()
    print(game.build, 'projectile and drawn pose, authored pose on hide, script control and visible reload passed', flush=True)


if __name__ == '__main__':
    build = sys.argv[1]
    profile = {'1.0': 0, '1.2': 4}[build]
    game = Game(build, profile)
    pid = None

    def lab_pid():
        state = game.tool('game_status')
        return next(lab['pid'] for lab in state['labs'] if lab['game'] == build)

    try:
        assert not lab_pid(), 'close this fixture’s lab before launching it'
        game.tool('game_launch', profile=profile, go='load', save=195, fullscreen=False, wait_s=65)
        pid = lab_pid()
        assert pid
        if not any(mod['loaded'] for mod in game.call('mods.list') if mod['id'] == 'ragdoll'):
            assert game.call('mod.load', id='ragdoll')['loaded']
            game.later('mod.unload', id='ragdoll')
        check(game)
    finally:
        if pid and lab_pid() == pid:
            try:
                game.cleanup()
            finally:
                game.tool('game_close')
        game.close()
