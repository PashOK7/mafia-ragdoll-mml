# Ragdolls for Mafia

Physical bodies for **Mafia: The City of Lost Heaven** (2002), builds 1.2 and 1.0, as a
[MafiaModLoader](https://github.com/PashOK7/MafiaModLoader) mod. The dead fall where and how they were struck, the
knocked down tumble and get up the game's way, and the bodies stay in the world: bullets push them, cars feel them,
people trip over a body thrown at them.

The physics is [Jolt Physics](https://github.com/jrouwe/JoltPhysics) 5.6, the one MafiaModLoader pins.

## Download

For a clean installation, use the bundle with MafiaModLoader. If the game already
has a compatible loader, use the smaller mod-only archive. Extract either ZIP once
into the folder containing Game.exe. [Download the latest release](https://github.com/PashOK7/mafia-ragdoll-mml/releases/latest).

## What it does

- **Headwear.** The mod tracks the motion of the crown and the fit of the band.
  The fit uses the installed hat's dimensions. As it comes
  free, the band slides over the crown. The original hat moves with the band. Its loose body
  starts at that visible pose and inherits its measured velocity and rotation.
  Gunfire, vehicle impacts and ordinary falls all use this fit. The hat collides with the scene,
  vehicles and ragdolls in Jolt. A bullet can strike the visible surface and tip a hat resting
  on the ground.
  The detached hat has a cloth lining and a sweatband inside its original shell. The mod uses the installed
  model's exterior mesh and textures. Where the original head ends at the brim, the mod builds a rounded
  crown from that character's head outline and face texture at each level of detail. After a hot
  reload, cached characters acquire the updated geometry when Mafia next loads their model file.
- **Death.** Whoever dies near the player (a person of a mission, a traffic pedestrian, the player) becomes a ragdoll
  from the pose he had a tick before the game reacted, moving as his animation moved, pushed by what killed him: a
  bullet where it struck, a car at its speed, an explosion. The game's death animation, while it plays, is the
  muscles' target for a moment; then the body goes limp.
- **Mission-placed bodies.** A visible scene model with a complete human rig and a stable, ground-supported lying
  pose can use ragdoll physics. The mission takes control back when it hides the model or changes its pose.
  Hiding the model restores its authored pose if the ragdoll still owns the transforms.
- **Dropped weapons.** A compatible MafiaModLoader lets nearby weapon drops use the same Jolt world as
  the bodies. A weapon can land on a ragdoll and remains a native pickup with its ammunition. The SDK
  lets a controller hold and release the item or collect it into the player's inventory.
- **Model collision.** Loose weapons, released hats, SDK props and native mission props use one rigid
  surface built from the model's triangles. The same projectile, blast and contact code serves the
  enrolled objects. Humans and dogs use articulated anatomical shapes. For dead humans, the
  most recently drawn skin provides a separate triangle query for hits where the model exposes
  skin data. Clothing does not change a limb's mass or contact shape. The old experimental
  `jolt.modelcontact` switch has been removed. Road vehicles use individual model parts with
  separate surface and mass data. Fast crossings can request extra collision steps.
  Native driving stays in the game. Rail vehicles use two-sided collision surfaces.
- **Explosions.** A grenade, a car blowing up or a mission's explosion throws every body within its reach away from
  it, each part by its own distance. Tommy can also ragdoll when the game gives him a heavy blast fall.
- **Knock-downs.** The game signals a vehicle hit on a mission character or the player. The mod also checks traffic
  pedestrians against moving cars when the native sweep misses. After a hard hit the victim falls and gets
  up with the game's own get-up, from the back or the front, blended from the pose his body was left in. A body
  thrown at someone knocks him over the same way. Nobody alive in a car's seat is knocked down: the game keeps him
  there.
- **Bodies in the world.** The street, the buildings, the kerbs and the cars around are in the physics (the loader
  gives the scene's meshes and the cars' models, including changes to door positions); a body never falls through a street that is not loaded yet (it
  waits for it). Bullets that hit a body lying on the ground push it and are taken from the game's own test, so a
  shot body moves where it was struck. Cars driven over or into bodies are slowed by them.
- **Trams and trains.** Drivers and passengers fall against the visible benches, walls and floor of their own
  carriage, including the rear train car. Bullets push the part of the body they strike, both on the fatal shot
  and after the body has settled. You can hit exposed body parts from the street, including after a rider falls out.
- **In cars.** A traffic driver becomes a ragdoll as soon as the game registers a fatal hit. Someone killed in his seat slumps there and stays in the cabin while the car drives, turns, brakes or
  crashes or moves with a mission script. When Tommy pulls a dead driver out, he reaches with both hands for the
  ribs, waist, hips or upper thigh, depending on what he can reach in the driver's current pose. He starts pulling
  once both hands reach the surface and keeps the same two contact points until he lets go.
  The legs follow under their own weight, and the body stays in the street when the car leaves.
  After a car explosion the native charred skeleton takes over. Bodies already simulated in a native seat
  keep their pose, motion and seat anchor in the replacement wreck. Dead traffic drivers retain the
  same ragdoll and receive the charred model when the traffic manager removes their original model.
- **The ragdoll camera.** While the player himself is a ragdoll and while he gets up, the camera circles his body:
  the mouse turns it round him, the wheel brings it nearer or further, and it keeps out of walls and cars; it blends
  back into the game's camera once he is up.
  On loaders with the camera provider SDK, higher-priority cameras can take over the view and the orbit releases
  its input capture until it draws again. Older loaders use the legacy camera and input API.
- **The dodge fix.** The original game's pedestrians who jump out of a car's way were hit where they had stood, not
  where they landed; they are tested where they are.

## Install

For a clean game, extract the first ZIP (**with MML 0.1**) into the folder containing
Game.exe and start Mafia. It installs both the ragdoll and the loader.

If a compatible loader is already installed, extract the second ZIP (**mod-only**) into the same game
folder. This updates only `mml/mods/ragdoll/` and preserves the installed loader.
The mod is on by default. Its settings are in **Options > Mods > Ragdolls**.
Other mods can be installed alongside it in `mml/mods/`.

If a modpack already loads ASI plugins from `scripts/` and you are adding MML for
the first time, select just the `scripts/`, `mml/` and `licenses/` folders from the
first ZIP and extract them beside `Game.exe`. This keeps the modpack's ASI loader
and graphics wrapper. An existing MML installation can use the mod-only ZIP with
its current host location.

Getting up on a tram or elevated train uses the walking floor of the carriage under Tommy's feet.
In the first-person passenger view his model is hidden. If he falls through a doorway, the game
returns him to world coordinates. A fall over open air keeps its downward speed.

## Settings (Options > Mods > Ragdolls)

| Tab | Setting | What |
|---|---|---|
| Bodies | Ragdolls | off releases living actors and stops the physics world. On resumes tracking and adopts nearby dead bodies |
| | Tommy ragdoll on F8 | opt in to toggle Tommy's ragdoll on foot. Press F8 again to get up |
| | Cars knock down | cars knock living people over as ragdolls (the player too) |
| | Cars feel bodies | cars are slowed by the bodies they push |
| | Bullets push bodies | bullets strike the bodies on the ground |
| | Blasts knock Tommy down | a native heavy blast fall uses ragdoll physics for the player |
| | Watched within | how far from the player people's poses are kept (a death starts from them) |
| | Bodies drawn | the bodies' capsules drawn over the world (to see what the physics sees) |
| | Rigid Jolt colliders | wireframes of nearby solver shapes: active loose bodies in green, sleeping ones in blue, and vehicle proxies in amber |
| Forces | Bullet's push, Whole body share, Spread of a blow, Fastest part | how hard a bullet pushes, how much of it moves the whole body, how far around the hit it spreads, the fastest it makes one part |
| | Strongest shot | the most momentum one hit gives a body (a script's huge damage stays a shot) |
| | Last shots kept | a living man's last bullets given to his body when he dies within this time |
| | Blast's push | how hard an explosion throws the bodies within its reach |
| Camera | Camera on the body | the ragdoll camera on or off |
| | Mouse turn, Nearest, Furthest, Softness, Back to the game's, Starts further by | how it turns, how near and far the wheel brings it, how softly it follows, how long it blends back, where it starts |

The same keys are in `mod/config.json` (the defaults); what is changed in the game is kept in
`mml\data\ragdoll\config.json`.

For a non-finite rigid-body incident, enable `rigid_nonfinite_trace` with `config.set`.
`ragdoll.rigid_diagnostics` reports the number of incidents and the first failing stage's
substep and fields. The incident log records the last finite pose, the first invalid pose,
and recent contact data identified by numeric body and subshape IDs.

## To do

- Add ragdoll physics for dogs.
- Detect bodies loose in an exploding car's cabin for charring.

## Cost

About 0.3 ms a frame with six bodies lying near the player and a dozen people around, 0.6 ms with twenty-two
(measured with MafiaModLoader's `profile`); bodies at rest sleep and cost little.

## Diagnosing a driver pull

Mafia records the latest pull in `mml/data/ragdoll/driver-pull.json`. The two previous captures
are beside it with suffixes `.prev` and `.prev2`. Each rendered sample records Tommy's native and
drawn shoulder, elbow and wrist positions in world metres, left arm first, along with the grip phase.
Run `python tools/analyze_driver_pull.py <capture>` for the elbow path relative to each shoulder
and the time of the fastest change in the IK correction. Older captures retain their original fields.

## Diagnosing contacts

Set `pedestrian_trace_to_disk` to `true` for the pedestrian contact and jump JSON captures.
This option is independent of the ground recorder. `ragdoll.model_physics` exposes the most
recent solid cooking failure in `last_solid_failure`, including mesh, partition and Jolt volumes.
An entry with `body: false` and `reason: "uncookable_model"` in `ragdoll.dropped_items` remains
under native control.

Set `ground_contact_trace` to `true` in the ragdoll data config and reload the mod to enable recording.
For active ground ragdolls, the recorder retains 16 recent steps for the head, chest and pelvis.
When a sampled centre is more than 35 mm below an upward-facing native or Jolt surface, it writes a
`ground trace incident` and the preceding steps to `mml/logs/mml.log`.
The record includes pre-step and post-step centres, incoming velocity, solver step count and contact
callbacks, native and Jolt surface queries, collider bounds and the current model joint.
`ragdoll.inspect` shows how much history has accumulated and which parts have triggered.

## Building

Use the [MafiaModLoader host and SDK](https://github.com/PashOK7/MafiaModLoader/tree/f34bc81fef3e535825914f2e8190409f6ee11af3) validated with v0.1.74 or a compatible version.
The host restores native collision when unloading over a sleeping corpse.
The mod uses public host services for camera and input, vehicle and railway interactions,
projectile tracing, actor motion, dogs, frame transforms and visibility.
Pair the updated DLL with a loader that provides these services. Ragdoll v0.1.60
supports legacy loaders.

MafiaModLoader's repository beside this one (or `-DMML_ROOT=<its path>`), Visual Studio 2022 with the x86 tools:

```bat
cmake --preset x86
cmake --build --preset x86-release
```

The mod is in `build\x86\out\mml\mods\ragdoll\`. `python tools\deploy.py` copies it into the labs named in
MafiaModLoader's `mml.config.json` and reloads it in a running game; `python tools\pack.py` makes the players'
downloads in `build/dist/mafia-ragdoll-<version>-player/`. The default builds both.
Use `--mod-only` or `--with-loader` to select one, or `--existing-asi` to build the modpack bundle. Agents: read `AGENTS.md`.

## Credits

The ragdoll's physics comes from mafia-ragdoll (its own host before MafiaModLoader); Jolt Physics by Jorrit Rouwe and
its contributors (MIT).
