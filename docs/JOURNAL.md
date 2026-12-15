# Journal

What was done, found and tried, in order (newest last). Agents: read the end first.

## 2026-10-22: the port begins

- **Asked** (the owner): the ragdoll as a MafiaModLoader mod in a repository of its own, made "until it is ideal".
- **Made**: the repository (CMake against MafiaModLoader's SDK and its pinned Jolt 5.6, `tools/deploy.py` into the
  labs); mafia-ragdoll's physics copied as it was (`ragdoll`, `jolt_ragdoll`, `jolt_world`, `knock`, `collision`,
  `tunables`; its `game.h`, `game_build.h`, `mathx.h` are the SDK's now); `scenery.cpp` on the loader's scene pieces
  (a piece's matrix split into a proper rotation and its scale; water faces found by `world_water`: a level triangle
  at the water's height); `vehicles.cpp` on `actor_meshes`; `core.cpp` the ragdoll part of mafia-ragdoll's core on the
  loader's services (humans_list, pedestrians_list, the hit events and hit_filter, bullet_shape, human_hit,
  human_get_up, frame_watch, hook for the dodge fix). The bones are written through `bone_set` (the loader updates
  the model and keeps the pose drawn for the get-up).
- **Loader services added on the way** (MafiaModLoader): `scene_ready` (every visual of a box among the pieces: a
  body put there does not fall through a street not loaded yet), bone_set's model lookup cached a frame (a ragdoll
  writes twenty bones a frame), a pedestrian's bullet told with the point it struck.
- **Seen** (1.2 lab): the mod loads, the world starts around the player (the taxi a body of 20 parts, 23 scenery
  pieces, the river's 54 water faces left out); a person shot dead becomes a ragdoll from the last tick's pose and
  lies on the pavement.
- **Seen** (1.2 lab): a traffic pedestrian shot dead lies where he fell (he had walked on 10 m since the list was read:
  not a jump); the ragdoll waited 0.02 s for the loader to say the ground was there. A car at 7.4 m/s knocked a person
  over (a knock-down ragdoll; the same car's next hits, the game's damage, killed him: as in mafia-ragdoll). Bodies
  knocked two pedestrians over, who got up the game's way; a hot reload adopted the three corpses again from where
  they lay. The player's Thompson on a corpse: two bullets taken by the mod's hit filter (the game's own test found
  the dead person's collision, which follows his bones), the body pushed.
- **Fixed**: people walking past corpses fell over them (487 "blows" in four minutes, two knock-downs): a blow now
  needs the body to move as a thrown one (1.5 m/s where it touches); a body shoved by the walker's own feet is none.
  The scenery's sets came every tick: the host gave its pieces in no fixed order (the signature is a sum now), and it
  scanned every frame because the focus came every tick (fixed in the loader).
- **Seen** (both labs, after the fixes): a person shot dead becomes a ragdoll and lies with his pelvis 17 cm over the
  pavement, in 1.2 and in 1.0; the scenery's sets stay put while nothing changes.

- **Measured** (six corpses in each lab, `profile {focus: "mod_ragdoll"}`): 0.84 ms a frame, then 0.30 in both builds.
  The loader's part went first (bone_set's model lookup, the scene walk: MafiaModLoader's journal). The mod's own:
  - a corpse at rest was written every tick and every frame: a body asleep whose bones nobody turned since our write
    (0.1 degrees) is written twice more and then left be (AtRest), until it wakes or the engine writes them;
  - the corpses at the feet of people standing never slept (the Jolt step 0.99 ms): each living person's capsules were
    moved every step by his idle sway of millimetres, and a kinematic body moved stays awake and wakes what it
    touches. A part within a centimetre and a degree of where it is stays there, its velocity zeroed once, and
    sleeps (the step 0.16 to 0.34 ms, with five living men standing in the pile);
  - the vehicles near were asked of the loader four times a tick (world_near sorts every actor): candidates four
    times a second, 20 m past the radius, filtered by where they are now; a destroyed one goes at once;
  - `ragdoll.state` with seven ragdolls passed its 1024-byte buffer and came back cut, as a string: one Fmt of any
    length (src/fmt.h) for the four copies. Each ragdoll says its `fastest_part` (m/s).
  What is left: the poses of the people near kept every tick (2 % of the frame, what makes a death start moving as
  he moved), the people's list, the Jolt step, the hits' shapes.
- **Learnt**: `human.hit` with `part` 1 to 4 (the limbs) takes 0.3 of the damage from the health (C_human::Hit
  0x5762A0): 300 on a leg leaves 10 of Paulie's 100. A test that means a death gives part 0 or a damage of 1000.
- **Made**: the settings page (Options > Mods > Ragdolls): two tabs, Bodies (ragdolls, cars knocking down, cars
  feeling bodies, bullets pushing bodies, how far people are watched, the bodies drawn) and Forces (a car's push, a
  bullet's push, its whole-body share and spread, the fastest a blow makes a part, how long a living man's last shots
  are kept for his body); every default in config.json. `tools/check_settings.py` lays it out in a running lab
  (panel.layout) and judges it with the loader's own offline check: ALL PASSED. deploy.py had kept a lab's
  config.json, the defaults (what the game changed is in mml/data/ragdoll/): it goes as built now.
- **Seen** (both labs): the page with the game's controls (1.0's in French around it); "Bodies drawn" ticked there
  reached the mod at once (the capsules over the six corpses, the sleeping ones violet).
- **Seen** (both labs): a man killed in a Bolt-Thrower's seat slumps over in it; with the player driving (2.5 s of
  throttle to 11 m/s, a turn, a hard brake) the dead passenger stays in his seat, 15 cm to the side in the turn and a
  few forward at the brake; into a lamp post at 12 m/s (1.2) he stays in, 30 cm forward. Moved by the loader's
  `vehicle.move` (no physics of the game's) the body stays seated too; the one that left the car had been carried
  through a shop's wall by it (the wall pushed it out) and once more when the car, given back to the game's physics,
  rolled into a shop front. A cabin's jump (a car teleported) is logged now ("cabin jumped"): none seen yet.
- **Fixed**: the player driving into a lamp post at 12 m/s was made a knock-down ragdoll (the game's crash hit on the
  driver is type 5, a car's), got up after 4 s under his own car, still seated, and died there. Someone alive in a
  car's seat is never knocked down now (the loader's human_get_up refuses such a man too). Seen in both labs: the same
  crash, Tommy alive in his seat with the game's own damage (169 of 200), the dead passenger still beside him.
- **Fixed**: a car teleported with a dead man in it (a script, `teleport`) left the body behind: the seat's spring
  dragged it 35 m after the car, through the street, and it arrived on the floor at 3 m/s. A cabin's jump now tells
  jolt_ragdoll, which carries every body seated in it by the same move and turn, at rest. Seen in both labs: a car
  teleported 32 m and turned 90 degrees, the passenger's pelvis at the same place in his seat to the centimetre.
- **Made**: the ragdoll camera (src/ragcam.cpp, mafia-ragdoll's ragcam on the loader): while the player is a ragdoll
  and while he gets up (his get-up's own track: state 4 with the game's 111 or 338; 5 s the most) the frame is drawn
  from a camera circling his body (camera_override, taken only then and given back after a 0.6 s blend into the
  game's camera), turned by the mouse (Aim X, Aim Y) and brought nearer by the wheel (Cycle Up, Cycle Down), those
  actions kept from the game meanwhile (action_capture: Tommy neither turns nor cycles his weapons), kept out of
  walls and cars (the game's collision but people). Its settings on a third tab, Camera; `ragdoll.camera`.
- **Seen** (both labs, `ragdoll.start` on the player then `drop`): the camera on his body at once; 0.01 of Aim X for a
  second turned it 80 to 95 degrees round him while his facing stayed; it stayed on him the 2 s of the get-up, blended
  back in 0.6 s and gave the camera back. In 1.0 his body lay behind a car and the camera looked into its wheel: the
  test against walls only took the static world; with the cars too it stops in front of the car (100 frames kept out).
- **Measured** (1.2 lab, the loader's `input.mouse {wheel: 2}` while the camera was on the body): two notches read
  0.6 of Cycle Up (0.3 a notch: 120 counts of an action's 400) and brought the camera from 2.98 to 2.26 m (0.87
  squared). (Written first as "not measured: the wheel reaches only the menus": it reaches the game everywhere.)
- **Seen** (1.0 lab): the player driving a Bolt-Thrower into Paulie at 11.1 m/s: a knock-down ragdoll (the game's
  type 8, 35 of damage), thrown 5 m, then killed by the car's next hits as in 1.2; his body 20 cm over the street. A
  traffic pedestrian shot dead lies on the kerb, his pelvis 14 cm over it. (A car the player was seated in by
  `world.seat` takes no throttle until his getting in has played: the first try reversed under the brake.)
- **Made**: explosions. The EXPLOSION event (after the game's own damage: its dead and knocked over are ragdolls
  already) throws every body within its radius and a half away from its centre, each part by its own distance
  ((1 - d/r)^1.5: the near side more, so a body turns), a third of it up; 12 m/s at the centre for a grenade's force
  of 400, growing with its root, 25 at most ("Blast's push" scales it). The living in it are knocked down ("Blasts
  knock down"). The game hits them with type 2, not 3 as the port believed (C_game::NewExplosion 0x5AAE10: the
  loader's SDK said 3 too, corrected there): with no vehicle behind it a type 2 is a blast now.
- **Fixed**: one hit's momentum is held to 120 N s ("Strongest shot"): a damage of 1000 (a script's, a test's) gave
  1000 N s and threw a body 12 m.
- **Seen** (both labs, the scripts' `explosion 6, 400`): two corpses 2 m from it thrown 4.6 to 7.3 m, a man 3 m away
  killed by it and thrown, a man 5 m away (67 of damage, alive) knocked 2.4 m and up again 2.5 s later.
- **Fixed**: bodies never floated ("no water known"): the port had not given jolt_world its water. It is the loader's
  world_water now, asked from just over each body (and from 12 m over for one sunk deeper) and taken only where no
  static face is between (the city's river is one plane under the whole city: asked from high up, every street had
  water under it), kept in cells of 2 m by 1 m for the mission. WaterFn takes the body's height.
- **Seen** (both labs, the city's embankment by Little Italy's bridge): a man by the parapet killed by a blast behind
  him flew over it into the river and floats there, his back and the back of his head at the surface (-9.99; the
  pelvis 0.6 to 0.8 m under, the parts' buoyancies as mafia-ragdoll had them: a body is hardly lighter than water).
- **Learnt**: the game drowns a person in deep water its own way: his health 0 at once, his alive flag kept while he
  panics and goes under ("x panika leh dolu", "!plachteni"), and he sinks to -137 m before it drops: no ragdoll then
  (he is far out of reach). The AGENTS.md place "the embankment" is the pavement beside it: the open water is 5 m on
  along +x (-1591.1, -33.8).
- **Measured** (1.2, 22 corpses near the player, 13 people tracked): 0.82 ms a frame; the bodies' capsules given to
  the loader's bullets every tick were 3 % of the frame. The loader keeps them until they are given again: a body
  asleep gives them once now (0.58 ms a frame). A sleeping corpse shot afterwards: two bullets on its capsules, taken.
  A restore point loaded with corpses lying: the game's own load brought them back and the mod adopted them again.
- **Fixed**: a leak. jolt_world gathers the splashes of the bodies and cars in water for mafia-ragdoll's water (not a
  part of this port): nobody took them, and a body floating in the river added fifteen a tick for as long as it lay
  there. A step's splashes are dropped at the next step now. And a body asleep on dry land no longer asks for water.

### 2026-11-08 — Reference parity: get-up and car handover (in progress)

- Compared the standalone reference read-only. The articulated solver is retained; its staged get-up was lost
  in the SDK service. MafiaModLoader now holds/fits/blends the real animation, tracks pedestrian collision cells,
  suppresses track lift and cancels handovers on owner unload. The mod cancels on re-knockdown, and supplies the
  current physical pose through optional human_get_up_pose before destroying the body (SDK bone-order mapping).
- Pedestrian car hits report a root position, not contact: fallback impulse acts at the centre as in the reference.
  Normal Jolt car contacts remain unchanged. No solver/tuning changes. Both-build runtime checks follow.
- Owner also reports missed taxi-waver contacts. Investigate the native pre-hit/boarding transition separately;
  no broad radius or flag patch is justified yet. Comparison record: ../MafiaModLoader/docs/RAGDOLL_PORT_REVIEW.md.

### 2026-11-08 — Parity fixes validated in both builds

- Final shared-service and port path passed 18 focused assertions in each build, serially: displaced-pelvis
  get-up sides, current Jolt pose, pause, re-knockdown, owner unload, pedestrian grid/native walking, native
  contact service and weak/strong car thresholds. Actual-pose handover also passed in the owner's native-D3D8 copy.
- Actual car convex hulls now meet living anatomical capsules in a sensor layer. Contacts are deferred until
  after the solver and submitted through the SDK's native vehicle-hit service when native contact was missed.
  The car's own approach is required; minor contacts/occupants/duplicate knockdowns are excluded.
- External strikes no longer disable the striking car's entire hull through the open-door occupant exemption.
  Genuine seated/doorway behavior remains. Centre-applied fallback impulses match the reference; articulated
  solver, constraints, masses and tuning remain. No additional user-facing settings.
- Natural taxi wavers with native proxies deliberately removed passed in both builds: native wave termination,
  hit before the car centre reaches the body and solid striking hull. Native boarding scripts are unchanged.
  These tests cover induced misses, not every cause of native missed collision. See the shared review for evidence.
- DLL SHA256 9B6447E668972692832AC829245E051EE8DF1CA406C05A5123CCF3248D8DEAE4 and matching PDB installed
  in both labs and W:/Mafia10Fixes with host 5A8902E8...; owner copy restarted, only ragdoll loaded, original
  renderer retained. Lab water manifests restored and labs closed. No new crash during focused checks.

### 2026-11-08 — Get-up trajectory follow-up and hard-stop evidence

- Owner saw a 3.778 m get-up teleport. MafiaModLoader reproduced 3.966 m despite an initially correct fit: the
  native root-motion machine retained/restored its old fall trajectory. Host now clears obsolete root tracks
  and rebases the active trajectory with native RecompileMatrix after fitting. Physics solver is unchanged.
  Expanded shared regression (20 assertions including continuous native fall/get-up) passed in both builds.
- Rare low-speed dodge hard stop remains open. A curb stop was excluded by fresh modless reproduction; a
  controlled free-street dodge/strike did not stop the car like a stone. No speculative collision policy change.
  The mod now logs large speed drops near a pedestrian with native speeds/dt, Jolt velocity delta, animation,
  physical-body status and element/model separation. Bounded to once per car per 60 ticks, no UI setting.
- Final follow-up DLL FB195440FBA066B0EE2B6014F9D64057710209C57DCD284715EDD77E2BCDCD5C and PDB installed
  in both labs and Mafia10Fixes with host F78DCF7E... . Owner native-D3D8 continuity check passed, restarted
  PID 15164 left running; labs closed with water manifests restored. Rare hard stop remains open.

### 2026-11-08 — Lying spine axes from exact live memory

- Exact corpse 1AB5AAF4 in Mafia10Fixes had an approximately -179 degree initial middle-spine twist. Its
  anatomical fronts were consistent, but signing each against the standing root heading flipped one segment.
  Initial-pose limit expansion admitted the error. Rendering matched the physical state; this was neither a
  screenshot-only artifact nor the earlier get-up/impulse issue. Raw evidence in MafiaModLoader/build/ragdoll-joints-20261108.
- src/anatomy.h supplies the same ordered-landmark frames to Setup and Jolt Add, independent of root heading.
  Solver, muscles, masses and limits unchanged. New ragdoll.inspect {actor|pedestrian} exposes initial landmarks,
  bone-binding errors and actual Jolt angles/ranges without a new setting.
- Opt-in regression: cmake --build --preset x86-release --target ragdoll_trunk_axes, then
  build/x86/RelWithDebInfo/ragdoll_trunk_axes.exe. Passed curved lying fronts under opposite standing headings.
  Native lying A/B checks plus get-up/cancel/continuity: 11 assertions passed per build, serially. Native start
  pose is explicitly verified; render-only pose overrides do not reliably enter mission-tick pose history.
- Mod B3CC97E11B1170C06E4DC0ADF27DF4D82D36BF24D872551AF5D960D96236A596 and matching PDB installed in both
  labs and Mafia10Fixes; host unchanged. Labs closed, water manifests restored. Shared review documents one
  intermittent 0.721 m get-up sample not reproduced by a full trace, and the still-open rare car hard stop.
- Native Mafia10Fixes also passed six lying-pose assertions plus live DLL hash/only-ragdoll checks (eight total),
  PID 3308, RTSS attached, original D3D8. First restart had an RTSSHooks.dll startup crash before any body;
  triaged and retained, next unchanged launch passed. Shared Known gaps tracks the unconfirmed interaction.

### 2026-11-08 — Full skeleton calibration and walking-contact attribution

- Owner's next prone corpse (18BE9C94) still inverted its head and arms. Exact memory preserved in the shared
  build/rtss-focus-20261108 evidence. Initial skin was plausible; neck range -172..70 admitted inversion.
  Head/nose and hand/foot helpers used standing facing; all constraints were fitted/widened to a posed death.
- Read actual civil15 rest skeleton through SDK model_open/model_nodes/model_close. Production now caches
  only small rest poses per model, closes parsed meshes immediately, uses complete bone orientations for
  physical frames/helpers and calibrates joint axes in rest space. Axes move with each posed body; limits
  remain anatomical. Hinge motors use calibrated local normals too. Initial 24 skin/joint assertions and
  11 spine/get-up assertions passed initially; final both-build checks below supersede these intermediate counts.
- Person contact attribution now snapshots pre-push velocities and mass-weighted assembly momentum using
  Jolt's ragdoll owner. A foot-driven spinning limb is not an incoming thrown body. Push resolution still
  sees each preceding push's velocity. COM gating alone failed real walking checks and was rejected; exact impulse
  work supplied by each kinematic source is conservatively excluded from its later incoming-body energy.
- Owner then found weightless-body behaviour: the impact term bypassed the force budget and supplied 20 kg per
  touching part every frame. Shared SegmentMass now supplies the same 78 kg anatomical distribution to dynamic
  bodies and living proxies; full posed rotations also reach those proxies. Walker-powered impact plus overlap
  correction shares one maxForce*dt allowance per person. Incoming dynamic reaction is separate. No mass inflation,
  tuning reduction or new setting. Native animation remains kinematic, coupled with finite effort.
- Final DLL ECB39D43FEDC5F01DA72563D9FF70E372A125F8138F5C10D7AC85E466E2C60F7 / PDB 75FDA2FB...:
  43 assertions passed per serial lab (native Paulie/civil15 deaths, fixed joint limits, actual head/elbow skin
  axes, get-up/cancel, four real corpse crossings, shared effort). Physical 9 m/s incoming bodies still knock
  the same walker over in both builds. Walking total force peaks at 700 N regardless of contact multiplicity.
  Full evidence is in MafiaModLoader/build/ragdoll-anatomy-20261108 and ragdoll-contact-budget-20261108.
- Exact binaries installed in both labs and native-D3D8 Mafia10Fixes with backups. Owner copy passed 28 anatomy
  assertions and nine final contact/install checks. A native velocity-sampling fixture failure was corrected to
  measure lasting physical displacement instead of a brief >0.25 m/s peak; no production retuning. Both labs closed,
  original water manifests restored, owner window visible. Shared review retains rare dodge/car-stop and get-up
  outlier limitations. RTSS crash root fix belongs to the host; read its shared journal before investigating anew.

### 2026-11-09 — Palm geometry and local bullet impulse

- The host resolves a registered corpse's current capsule and forwards its exact contact. `HitFilter` now passes
  that part to `Kick` instead of redistributing its local share by distance. The whole-body share and per-tick
  caps still govern the response. `ragdoll.state.last_bullet` exposes the capsule, body, contact and local velocity
  increment for diagnosis. Legacy hits without a capsule still use the distance-based path.
- `HandShape` describes elbow, wrist and palm tip in forearm space, with palm direction calibrated from the
  model rest pose and carried by the actual bound wrist. Bullet capsules and Jolt's compound forearm both
  use that geometry. The wrist retains its pose as part of the forearm rigid body.
- A native 1.0 exit dump showed Jolt body destruction after the physics world was gone. The world is explicitly
  created and destroyed by Start/Stop, with process teardown left to the OS. A 1.0 ExitProcess check with a live
  ragdoll returned zero. See the shared journal for the unrelated fail-fast from direct exit in the 1.2 lab.
- DLL AE8804E3... with host 6E969ED2... installed in both labs and W:/Mafia10Fixes. Both palm projectiles and
  native hit filters passed on both builds and the owner's copy. Each lab passed 43 prior anatomy/get-up/walking
  assertions with the palm collider. Evidence and rollback files are in MafiaModLoader/build/ragdoll-bullets-20261109.

### 2026-11-09 — Use the actual solver input for car reactions

- The owner's vehicle trace showed 3 m/s per tick from this mod after an Omerta load. The live paused car
  had a compound centre of mass 1.6 km away, no current Jolt contacts, and a 15348.97 m/s request clamped
  by Jolt to 500 m/s. Comparing the solver output with the unclamped request produced a fictional impact.
- `ApplyKinematics` now reads both velocities back immediately after the clamping setter. The host separately
  fixes the rigid model vertex transforms that misplaced two parts of the compound. See the shared journal.
- DLL B4A6C097... is installed in both labs. The 1.0 slot 230 drive gave no fictitious reaction and a 1.2
  drive into a physical corpse retained the real contact reaction. Evidence: MafiaModLoader/build/vehicle-trace-20261109.
- The airport repeat was still running the old binary. Updated Mafia10Fixes to B4A6C097... and the paired
  host D8D4B506..., then restored the live mission with the car back on the ground. Verified the exact
  loaded DLL and correct positions of both previously misplaced car parts in PID 25280.

### 2026-11-09 — Keep native driving and living hits isolated

- Publish bullet capsules for dead actors only. A live puppet keeps native hit detection and gets its 17
  capsules after it dies. The paired loader fixes the x86 mid-hook flags responsible for the airport misses.
- Export car reactions only for the current step's solid kDynamic contact. Clear the previous reaction before
  a new step can return early. Both labs had zero reaction during a clear drive and a nonzero reaction upon
  contacting a corpse. Keep the original solver velocity readback from the previous change.
- Remove the pedestrian movement sweep's nearest-car inference and leave world obstacle hits to the engine.
  Keep the dedicated pedestrian car sweep/hit correction, gated by enabled and car_knockdown, and retain the
  animated proxy fallback. The latest 1.2 taxi path missed the selected waver and was inconclusive.
- DLL 11F1CBCE... installed in both labs and the owner copy with host 59EA85E8.... Owner PID 18072 has the
  matching DLL active and the airport mission restored and paused. Evidence in MafiaModLoader/build/vehicle-trace-20261109.

### 2026-11-09 — Inspect a sideways slide after a crowd strike

- In the owner's Omerta city mission, 0x18E6E20C and 0x18E6EC0C both started on the same native tick with
  almost 12 m/s in +X from the last two poses. The car's hit direction was predominantly -Z. The last body
  moved 2.63 m towards the native wall face. The current clamp lets a rapid pose change supply a full-speed
  sideways seed. The capture establishes the seed and final contact, but lacks the original pose pair needed
  to identify which native animation transition produced it. See the shared journal and the incident capture.

### 2026-11-09 — Seed pedestrian motion from the native position

- Track continuous native element movement alongside the rendered pose. A missing tick, model replacement,
  clip switch or over-limit position change invalidates the pair. Bone differences give relative limb velocity
  and turning, with zero mass-weighted linear mean. The native position change supplies the body's translation.
- The opt-in `ragdoll_pedestrian_motion` target links the production seeding code and checks a 20 cm pose jump,
  3 m/s native running with limb motion and the no-history path. Both builds passed 11 live checks for
  pedestrian handover, car-hit thresholds and bullets. The original wall route was not replayed.
- DLL 1D8E110B... installed in both labs and hot-reloaded in Mafia10Fixes PID 18072, generation 2. Verified the
  running hash without restarting or loading a save.

### 2026-11-09 — Preserve NPC blast gameplay and let an awake body recover

- The exact garage two-car sequence demonstrated a mission regression: the first blast's physical knockdown
  moved Enemy1 about 2 m and the second blast no longer killed him. The scripted vehicle transfer depends
  on his death. Surviving NPCs keep their native reaction to the blast; the player's optional knockdown and
  existing physical bodies still receive the blast. The original mission script transferred the occupied car
  with the corrected port in the 1.0 lab.
- Gameplay recovery measures quiet linear and angular motion on support, independent of solver sleeping.
  The original 2.5 s minimum and the ten-second fail-safe remain. On the garage replay with sleep disabled
  for the fixture, Tommy's native get-up began at 2.512 s. Both builds passed the carried-player blast checks.
- Port 544F3E04... installed in both labs and in Mafia10Fixes, hot-reloaded generation 3. Evidence and rollback
  binaries are in MafiaModLoader/build/vehicle-trace-20261109.

### 2026-11-09 — Native garage floor and same-mission reload

- Merge the game's finite two-sided 0x83 collision slabs into the local Jolt scenery. A native ray and a sphere
  sweep confirmed the missing slab's physical plane. The same explosion made the old body fall through the
  floor before reaching its edge. The new body stayed on the slab and got up in both builds.
- Stop pose, camera and interaction overrides while the host reports a native load. Reset physical bodies,
  bullet shapes, pose history and the camera on `GAME_LOADED` even if the game kept the scene and Tommy's model.
  Existing frame watches still follow those models until release. Native Retry from a dead body below the map
  restores the real checkpoint in both builds.
- Port BAED20C1... with host 7B7E4040... installed in both labs and Mafia10Fixes. The exact checkpoint and the
  user's pre-install position were verified. See the loader journal for the crash boundary of the fixture,
  runtime evidence and the rollback files.

### 2026-11-09 — Preserve Tommy's native weak blast reaction

- A live garage blast took 27.53 health and triggered a false physical fall. The controlled stock run kept
  Tommy on his feet at the same range while receiving the original damage.
- Tommy's optional living blast ragdoll now requires a type-2 hit above the native 100-damage threshold
  and a native fall animation. The engine handles light damage and medium hit animations directly.
- Twelve live checks passed per build, covering the two weaker ranges, the close fall and get-up, and
  same-mission loading. Port A2B8068D... installed in both labs and hot-reloaded in Mafia10Fixes generation 2.

### 2026-11-11 — Report body support to native car usability

- Tag car wheel hulls with native S_wheel indices, independent of compound part reordering. Physical
  body contacts below the tyres supply an additive support mask for the host's new optional
  `vehicle_support_hook`. The snapshot clears every physics step and world reset. Disabled car
  reactions, absent cars, hull/side contacts and sensors report no extra support.
- The native `ISCARUSABLE` predicate now receives the completed external contact state. Jolt keeps
  ownership of those contact forces. The loader restores the temporary on-ground additions after
  its native gameplay query and removes the provider at fault/unload.
- Both builds passed 15 host query/lifetime checks and the physical-body fixture with corrected
  bool-in-AL readers. With native road-contact mask zero, real wheel/body support made the
  predicate succeed. Driving away cleared it. A genuinely inverted native car stayed unusable.
  The exact owner story route was not replayed.
- Port E2B4012C... and loader B0845893... installed in both labs and Mafia10Fixes. The owner's saved
  garage state was restored after the update. Rollback files and the repeated fixture are under
  MafiaModLoader/build/wheel-support-20261111. See the loader journal for the corrected test ABI,
  native address witnesses, restart details and save-file verification.

### 2026-11-11 — Preserve the pedestrian pose at native car contact

- The dodge correction's sweep rollback also undid positions committed by its hit handler. Each
  sweep now owns its swaps, nested hit scopes mark all matching records committed, and restoration
  preserves native position changes and model replacement. Exception cleanup restores untouched swaps.
- Reproduced a separate 1.500 m start discontinuity in 1.0: moving the visible pelvis and invoking
  native car contact in one game-thread command still initialized physics from the previous tick.
  Capture the skeleton before the native hit, and use it only when the model and all 20 frame identities
  still match. A rebuilt skeleton uses the fresh current pose with no historical motion. Same-clip
  history uses the latest previous sample for relative limb velocity, preserving native bulk velocity.
- Added pedestrian_position regression executable. It and pedestrian_motion passed. The SDK fixture
  in MafiaModLoader/tests/game/test_pedestrian_handover.py passes four checks in each game build;
  ten existing native contact/get-up checks also passed per build with real traffic pedestrians enabled.
  Tests ensure the player is seated and the camera is within the native contact distance.
- ragdoll.state.car_handovers retains 16 bounded transitions: tick/serial, pre-hit and initial pelvis,
  maximum initial skeleton gap, chosen pre-hit pose, motion history, native sweep commitment and first
  solver-step displacement. Large pose/first-step changes alone emit concise log messages.
- Installed port 5A0DA231... / PDB E5FA51EB... in both labs and hot-reloaded Mafia10Fixes PID 25528
  generation 2. All 206 native save hashes were preserved. Source/runtime backups and the owner's four
  pre-update hits are under MafiaModLoader/build/pedestrian-handover-20261111. Those hits lack a pre-hit
  skeleton sample, so the owner's exact rare teleport has not been conclusively assigned to either bug.

### 2026-11-11 — Follow the reported body anomaly beyond initial creation

- The owner saw another unnatural fall and teleport after the previous update. Captured contacts 8/9
  have zero initial skeleton gap and first solver movements of 0.0414/0.0017 m. These do not explain the
  visible anomaly. The second native car trace is retained for 3.5 s; the first hit is outside that window.
- Retain up to 128 pose samples for each of the 16 recent car contacts, through age 3.5 s. Stages 1/2
  sample before/after tick pose application, 3/4 before/after render-begin application. Samples include
  physical/drawn pelvis, maximum skeletal origin error, fastest segment speed and native element position.
  Sample the first transitions densely, then at 0.1 s intervals; paused renders do not fill the buffer.
  Drop invalidates the tracked body pointer. Diagnostic faults are guarded separately from pose writes.
- ragdoll.state stays compact (sample count and maximum post-apply render error). ragdoll.handover reads
  a retained actor's samples after recovery. Physics settings and solver behavior were not changed in
  this follow-up. Seven real contact/render checks passed in each build, including actual pelvis fit.
- The SDK fixture explicitly probes the native car-hit distance gate rather than treating native success
  as proof a hit happened. Both builds bypass the 20 m distance test when element byte +0x50 is nonzero;
  its broader meaning is left unnamed. Distant ineligible contacts can merely deactivate the element.
- Port 3542AF0C... / PDB 7E294708... installed in both labs and Mafia10Fixes, with loader FC5257CB...
  The owner's mise15-mesto checkpoint was restored in new PID 26876. The intermittent visual report is
  still open; the new trace is for distinguishing physics displacement from model application on recurrence.
  Evidence and preimages: MafiaModLoader/build/pedestrian-handover-20261111 and build/cursor-return-20261111.

### 2026-11-12 — Observe the reported corner-to-corner pedestrian transfer

- The owner described right-corner impacts followed by bodies appearing at the left corner in
  Mafia10Fixes PID 21276. Added last post-world skeleton snapshots, identity/freshness validation,
  and stage-5 body samples, without changing initialization or collision response. After observer
  E4CA19BB... generation 2, the owner confirmed a recurrence. All six retained starts have zero
  previous-world/pre-hit and initialization gaps; pelvis matrices after world drawing follow physics.
  The last body accelerates around age 0.048 s. Matrices alone do not establish actual skin pixels.
- ragdoll.handover now also retains up to 192 car-contact records per transition for 3.5 s, matched
  by the body's opaque owner identity: car hull part, body id, normal, depth, sensor state, callback
  velocity, car origin/right/forward. Both per-transition and global contact losses are reported.
  Paused steps clear old contact diagnostics. An old unstepped row cannot claim a recycled body's step.
- Nine handover/render checks pass per build, including separate same-command matrix edits and
  post-world samples. The first 1.0 fixture failed with accepted=false/no transition after a successful
  camera probe; the next complete run passes nine. Native Bolt-Thrower corner drives record contacts
  in both labs; no exact owner transfer was reproduced. Some targets were missed; one crowded trace
  records global contact truncation. Those limitations are retained, not counted as clean reproductions.
- Port 2F791D64... / PDB 4B161450... installed in both labs and owner PID 21276 generation 3.
  Binary preimages and receipts are in MafiaModLoader/build/pedestrian-teleport-20261112, alongside
  the owner's six full recurrence traces. Another owner recurrence is requested. This is diagnostic
  progress; the intermittent visual report is not fixed or explained yet.
- Test games were closed and their original water manifests restored bytewise; owner PID 21276 was
  left running. Actual car axes, rather than the intended approach offset, identify the contact side.

### 2026-11-14 — Record pedestrian movement even without a physical body

- The owner's second `civil31.I3d!` incident also had three hits without body creation. See
  MafiaModLoader/build/pedestrian-trajectory-20261114/owner-incident.json for the old-process data.
- `ragdoll.trajectory` returns the latest contact or the latest for a named pedestrian. The observer
  keeps the last drawn pose if available, pre-hit data, the native hit event, handler return, native
  tick completion, physics step, ragdoll tick completion, render preparation and world draw.
  Samples track element, model, pelvis and physical positions, health, animation, and velocity.
  The hit records the car basis, damage and disposition of any body creation attempt.
- The budget is 16 contacts, up to 256 samples per contact for 1.6 s. The later phase rate is
  capped, missed samples are counted, and model/pelvis destruction closes the record. A position
  change of at least .75 m between samples within 200 ms syncs the first candidate to disk. The
  latest completed native contact is also saved. `pedestrian-jump.json` and `pedestrian-contact.json`
  in mod data are atomically replaced. The threshold selects evidence and does not diagnose a bug.
- Both labs used a controlled pelvis displacement followed by native vehicle contact, with
  physics disabled and with it enabled. All four traces captured the injected pre-hit change
  and all expected stages, saved a matching jump file and reported zero dropped samples.
  This validates the observer. It did not reproduce the owner's unforced visual jump.
- Deployed observer with SDK model alias fix to owner PID 17684, loaded profile 1 save 500 on
  pause. EAX verified. Backups and verification logs are in MafiaModLoader/build/pedestrian-trajectory-20261114.

### 2026-11-14 — Keep physical cars under the bumper camera

- The owner reported pass-through bodies and similar fallback pushes. In the owner process the
  TruckBx00 model root was hidden (0x2000003C), actor_meshes returned zero, and the recent handover
  had zero car contacts. The mod depended on rendering visibility when initially collecting a car.
- Vehicle collection now uses appended actor_meshes_ex with MML_ACTOR_MESH_HIDDEN_ROOT when the
  host supports it. Hidden child visuals remain excluded. The fallback keeps compatibility with
  older hosts. Shape input is the loaded model's finest-LOD native triangles, transformed to the
  car frame and assembled as per-visual convex hulls with native wheel identities. No box substitute.
  `ragdoll.vehicle` now reports the current or named car's actual physical compound for diagnostics.
- C SDK hidden-root fixture passes four checks per build. An isolated truck-driving fixture starts
  physics under camera 12 with the root already hidden. Both builds acquire 18 visible-child meshes
  (1375 triangles), produce measured car/corpse contacts and move an already physical corpse >1 m
  with >7 m/s peak part speed. Return to external camera preserves the physical car. Initial fixture
  mistakes and failed receipts are archived, alongside the corrected results.
- Installed port 97B7E11E8EB7ED5E4C3A5CB54FC1DD67633E940766B5C7DBF67DC3A6297C56B4
  with matching PDB in both labs and owner, on host 1BEB2DD9.... Owner's full native restore point was
  reloaded. PID 19940, camera 12, actual 3000 kg car compound registered, root hidden, 20 source meshes /
  1379 triangles in the current live car. Full EAX retained, ordinary time scale 1, native pause menu.
  The owner briefly saw the deliberate zero-time restoration hold as a hang. The process responded.
- The recent trajectory also captures native animation moving the model 5.202 m while the physical
  body moves 0.095 m before pose restoration. This remains separate from the missing car collider.
  Evidence and preimages: MafiaModLoader/build/vehicle-hidden-root-20261114. Both labs are closed.

### 2026-11-14 — Sweep only the current part of a traffic dodge

- The latest matching draw and handover records put the native 2.388 m jump before pedCarHit. The
  first physical pelvis step moves about 3 mm. The post-world CPU sample already contains the new root.
- Reproduced the native rewind in both builds by playing actual dodge 323 and inserting a native car
  across the already travelled path. The removed heuristic inferred a moving car by proximity. Replace
  that behavior with the normal collision sweep from the previously accepted element root, leaving the
  proposed animation endpoint, hit classification and correction to the game's own function.
- Both builds pass the native versus fixed dodge A/B, including a car ahead stopping movement, and
  all nine checks in the existing same-tick pre-hit handover case. The executable changes are confined
  to the sibling ragdoll DLL. Records and rollback files are in MafiaModLoader/build/pedestrian-teleport-20261114-2100.
- DLL 87379006... is installed in both labs and staged for the next Mafia10Fixes launch. The owner
  process still uses the previous DLL until restart to preserve the paused scene and its current bodies.
- Follow-up hot-loaded that exact DLL into Mafia10Fixes PID 27624, generation 2, once no physical
  bodies remained. Verified the live artifact hash. Sixteen checks pass per build in the final sequence.
  The intermittent get-up test error used a target killed by the synthetic hit. The fixture now checks
  that the same pedestrian model survives as a physical knockdown before dropping it into GetUp.
  No additional production change was needed for that test error. Owner replay remains pending.

### 2026-11-15 — Use collision forces for every vehicle-impact body

- The owner had a current native vehicle with 15 model pieces / 2442 triangles but no Jolt body.
  The latest contact showed an upwards/forwards velocity before physics and no car contacts. The
  loader now discovers and validates the occupied/last vehicle even outside the native general lists.
- Removed the artificial car-impact impulse, Ragdoll::Impulse and car_push. Vehicle-impact bodies
  have no animation-driven muscle targets. This covers both living knockdowns and lethal hits.
  The striking vehicle's actual model mover is registered at body creation and retained near its
  victim until the vehicle leaves or is destroyed. Empty hull extraction retries.
- The final live block passes 29 checks per build, including real bumper-camera truck/corpse
  contact, detached-car contact validation, absence of the launch impulse and pose continuity.
  Evidence is in MafiaModLoader/build/car-impact-20261114. The full offline suite has three
  outstanding failures detailed in MafiaModLoader/knowledge/notes/car-impact-20261115.md.
- Installed DLL 5505A21D... with host 34B23E81... in both labs and Mafia10Fixes. The owner scene
  mise07b-saliery was restored through the native restore point and left in the pause menu.

## 2026-11-18 — Clark's Motel, live settings and simulation costs

- The first 15 seconds of 04-03 previously produced four artificial vehicle hits on cinematic
  doubles in each game build. Supplemental car sweeps now apply to traffic pedestrians. Mission
  characters and Tommy still respond to native vehicle hits. The same save now has zero
  ragdolls in the opening on both builds.
- The master switch releases living actors and physics resources. The bullet switch also clears
  pending impulses and registered corpse shapes. Animated doors and changes to car-part membership
  update the hull while unchanged parts reuse their geometry. Existing cabin constraints survive.
- Solver, car motion and timers now use the full mission interval. Water exclusions follow each
  mesh placement. Pose snapshots sample each bone matrix once. Removed unused car reaction and
  splash outputs while keeping vehicle contact forces and buoyancy.
- Both labs passed 70 freeride checks and 13 pedestrian checks each. Four standalone x86 tests
  passed, including six 100 ms steps in Jolt and a shared terrain mesh moved across the waterline.
  In one 600-frame sample per DLL with 13 tracked actors, mod time went from 0.264 to 0.255 ms/frame.
  Installed in both labs and packaged locally as mafia-ragdoll-0.1.0-2026-11-18.zip, DLL EB850044….
  MafiaModLoader's knowledge/notes/ragdoll-audit-20261118.md records full hashes and limitations.
- The owner subsequently requested installation in Mafia10Fixes. The installed and live DLLs match
  EB850044… in PID 29072, generation 2. The previous DLL and PDB were backed up in the host checkout
  under `build/owner-ragdoll-20261118-201637-054203/`. The mission remained paused.

## 2026-11-18 — Player ragdoll hotkey

Press J on foot to start a living puppet and press it again to use the native get-up. The Bodies tab
exposes `player_hotkey` as a rebindable key. A seated or dead player, a paused mission and the master
switch guard the action. The key leaves a native knockdown on its normal recovery path.
Both labs passed all 15 ragdoll audit assertions (8 for the new bind) and the settings layout checks.
The owner's running Mafia10Fixes registered J after hot reload, with live DLL 8286544B….
The previous binaries and mod settings were saved in MafiaModLoader/build/ragdoll-player-key-20261118-202115-528752/.

## 2026-11-18 — Railway passengers

Get-up now checks the native walking floor in the selected carriage. The player returns to a
clear first-person view while the carriage moves. A descending passenger who has lost that
floor and fallen below it leaves through the engine's railway exit. If the street or a platform
has already been crossed, the mod restores the feet to it and clears the underground fall speed.
Open-air falls retain their position and speed.

Both labs exercised the streetcar, the elevated train and its trailing carriage, including
recovery after a mod reload. In the owner's paused 1.0 game the new DLL (3ADCB929…) returned
Tommy to the street with the same horizontal position and health. The host checkout records
the native functions, scenarios and before/after measurements in
`knowledge/notes/ragdoll-audit-20261118.md`.

## 2026-11-18 — Ready-to-install player archive

Removed the temporary J hotkey and its settings row. Bridge commands still exercise the same
gameplay transitions. The with-loader archive can be installed beside Game.exe on either build.
It includes the regular x86 host, core, wrapper, FFmpeg and x64 sidecar. Jolt is linked into the mod.
Both extracted installations passed 38 checks apiece. A separate hello_side mod installed afterwards
counted 64-bit frames and queried the player in each lab. The archive contains only core and ragdoll
under mml/mods. Mafia10Fixes hot-loaded the release DLL A20F181B… as generation 5, with zero ragdoll keys.
The archive is `build/dist/mafia-ragdoll-0.1.0-2026-11-18-with-loader.zip` (14,701,707 bytes).

## 2026-11-18 — Two player downloads

The mod-only ZIP writes exclusively to mml/mods/ragdoll, including its Jolt notice. The
clean-install download includes the same payload and a nested MML 2026.11.18-71d2377a base.
Extracting the outer ZIP preserves any installed host. The packer pins all base file contents.
Both labs passed 38 assertions with just the base and ragdoll. The host repository builds
the full runtime and optional video package. Both downloads are under
`build/dist/mafia-ragdoll-0.1.0-player/`.

Repacked the clean-install ZIP for one extraction next to Game.exe. All pinned base files
and the ragdoll DLL match the previously tested payloads. The mod-only archive remains
confined to mml/mods/ragdoll. Both installation layouts were checked by extracting them.

### Public release 0.1.0

The README links to MafiaModLoader and the player downloads. The requested backlog covers
dogs, tram drivers and passengers, and dragging a dead driver out when stealing a car.
The release assets use the tested one-extraction layout for both supported game builds.

The November 18 download labels put the bundle with MML 0.1 first. The second ZIP is
marked for players who already have the loader. Both retain the 0.1.0 ragdoll DLL.

### 2026-11-18 - Pulling a dead driver out of a car (0.1.1)

The native carjack starts paired animation tracks. The victim's track ends before Tommy lets go. Keep the pelvis attached to its seat during the reach, then apply a damped, bounded pull to the chest when Tommy's hands meet the torso and start to withdraw. The legs follow through their joints. The body still collides with the cabin and the street. The player's longer animation governs release.

The real-game regression uses the normal Action command, follows the physical pelvis through the door, checks Tommy's seat and moves the car away from the body. Both labs ran the scenario. The 1.2 lab also ran it with external Mafia Fusion Fix. The existing-ASI bundle adds MML under `scripts/` while preserving the player's proxy DLLs. Local 0.1.1 packages use the MML 0.1 host. The published 0.1.0 assets predate this change.

### 2026-11-18 - Holding a driver through the doorway (0.1.2)

An impulse on the chest left the dead driver behind Tommy's hands. The new grip joins a point on the torso to a collisionless kinematic anchor. The anchor follows both hands through every physics substep. The initial 0.18 s takes up the gap to a slumped driver. The joint lets the chest rotate and carries the pelvis and legs through the ordinary anatomical joints. The mod drops the grip on interruption, teleport, body removal and world teardown.

The Bolt-Thrower exposed a second issue: the moving body registered an impact against its own holder and knocked Tommy out of his animation. Contacts between this body and its holder now skip the walking push and knockdown response during the grip. The regression measures hand-to-coat distance and checks where the former driver lands in both game builds. Added the car explosion response of already-dead occupants to the backlog.

The final two-vehicle lab run passed 16 checks per build. Maximum sampled hand-to-coat error after take-up was 2 mm on the Bolt-Thrower and 35 mm on the freeride car. The owner's installed Community Modpack 1.0 also passed its eight checks with the four original ASIs still loaded. Adding the external Fusion Fix ASI reproduced a separate startup failure.

### 2026-11-18 - Falconer driver extraction (0.1.3)

On the Falconer the hands reach the belt while the previous constraint attaches to the upper chest, roughly 45 cm above the hands. Drawing that gap closed in 0.18 s caused the neck to reverse sharply. At grasp, rays from the hands now locate the surface of the nearest trunk segment. The joint stays on that segment until the hands open during the outward stroke. The body keeps its velocity on release. While the driver slides out, the mod reduces friction only against the occupied cabin.

The mod saves the latest extraction to `mml/data/ragdoll/driver-pull.json`. Run `python tools/analyze_driver_pull.py <capture>` for hand tracking, clearance relative to the outside tyre edge, settling and three-tick head motion. The log includes physical head position and neck rotation relative to the chest. The drawn head and nose points come from the engine's neck matrix after world drawing. Time is in simulation seconds.

At normal speed on the standard Falconer, the 95th-percentile angular deviation of the neck from its neighbours during the grip was 7.43° and 7.54° with the chest attachment (1.0 and 1.2). With the new attachment two runs per build measured 0.40–1.24°. In the final Falconer and Falconer Yellowcar runs on both builds, hand-to-coat separation after take-up peaked below 2 mm. Both feet settled at least 66 cm beyond the outer tyre line. All four scenarios passed the street landing, driver-seat entry and moving-car checks. Captures in the local `build/driver-audit/falconer-final/` directory contain 255 ticks each.

The Bolt Ace Pickup remains a separate geometry case. Its coat point briefly lagged by 11–15 cm in the wider test, despite completing the pull. An earlier Yellowcar run missed the follow-up seat interaction on 1.0. The final Yellowcar runs passed in both labs. The owner's Mafia10Fixes process loaded the final DLL (SHA-256 `bd73fc988e4911bfc27c06e580facbb305ccc3ab6103cfde774093c3e74d4397`).

### 2026-11-19 - Bolt V8 Touring traffic driver remains inside the car

The owner's 23:39:38 capture on November 18 contains all 255 simulation ticks. The game log and live actor lookup identified the vehicle as `Models/forvto11.i3d` and its driver as `civil02`. The grip lasted 0.72 s. After take-up, the coat followed 63.3% of hand travel and the worst separation reached 0.439 m. The pelvis moved 0.180 m outwards and settled 0.581 m inside the outer tyre. The earlier Falconer validation did not cover this model. The preserved owner capture is `build/driver-audit/owner-6e6dcd25b2bf.json`.

Driver-pull captures in the labs now include the source vehicle filename and, per tick, the deepest reported contact for each body segment against its own cabin mesh (triangle, source visual, world point, normal from cabin to body and penetration depth). The analyzer counts contacts pointing against outward motion while the settled grip lags by at least 5 cm. Missing contacts in this sample do not rule out other contacts or other colliders. Earlier captures can still be analyzed.

Spawning the exact vehicle model and driver in both windowed labs and using the normal Action key reproduced the failure. In the named-contact run on 1.0 and 1.2 the pelvis settled 0.49–0.50 m inside the tyre. The game allowed Tommy to enter the driver seat even with the former driver still in the cabin. The abdomen and lower chest repeatedly contacted the vehicle's `Box02` mesh with normals opposing extraction. The steering wheel also had contacts. The trace identifies the model mesh but does not establish a particular interior feature as the sole obstruction. Raw traces are in `build/driver-audit/touring-named/`. This is a failing gameplay regression and a working diagnostic on both builds.

### 2026-11-19 - Fit the driver to the seat back before extraction (0.1.4)

On the Bolt V8 Touring traffic model `forvto11.4ds`, the main mesh `Box02` includes the front bench. Triangles 16 and 17 form its broad sloping backrest face, 22 and 23 the narrow top, and 31 the side joining those surfaces. All use material 11 (`2BHA.BMP`). The local vertices and contact points in the two game builds agree. The pelvis and abdomen started across the backrest. The torso caught its top while the hands moved toward the open door. A secondary head contact was with the roof liner (triangle 108).

When the cabin becomes available, the mod probes both sides of the seat mesh at pelvis, abdomen and lower chest height. A correction requires at least two intersecting segments and a centre behind the front surface. The mod measures the clearance along the car's longitudinal axis and moves the articulated body together toward the knees before attaching the pelvis to its seat. This preserves joint angles and velocities. During the pull, the measured hand separation limits the turning moment on the coat. Jolt's internal-edge removal lets the body slide over triangle seams in the cabin.

Reducing the physics step during extraction still produced neck oscillations at the roof liner and was discarded. The final approach uses the existing neck joint's damped spring once the dying driver's active muscles have relaxed. Its target is the head angle at grasp, torque is bounded, and the spring is released with the coat.

The capture regression runs as `python -B tests/check_touring_pull.py <driver-pull.json>`. It checks the specific model, completed grip, tick spacing, hand tracking, clearance of the torso and both feet, release height and travel, jitter of the trunk and feet, final settling, neck rotation and the face point sampled after drawing. The original captures fail the check. Both labs also exercise the native Action interaction, a ground query on the pelvis, Tommy's driver seat and the corpse's position after the car moves.

The final six Bolt V8 Touring pulls (three per build, including two per build with the owner's type 5 hit and 101 damage) each produced 255 normal-speed ticks and passed the capture regression. The coat followed 99.31–99.97% of hand travel; maximum separation after take-up was 42.9 mm. Across individual pulls, the 95th percentile three-tick neck residual ranged from 0.87 to 3.00 degrees, and the drawn face residual stayed below 7.1 mm at that percentile. The nearest measured foot ended 0.52 m beyond the tyre. Neither build recorded a rise of the pelvis after release. Raw captures are in `build/driver-audit/touring-014-neck/`.

The two additional Falconer pulls passed the gameplay checks, giving 12 of 12 checks on each build. The DLL installed in the owner's `W:/Mafia10Fixes` matches both lab copies (SHA-256 `934a7b10ea89b79c5d3609530c41ad5ad9373a802cbd7b63ca153b8c3128ba64`). The previous files are in `build/driver-audit/owner-before-014-20261119-191656/`.

### 2026-11-19 - Match the physical driver grip to the outward stroke (0.1.5)

The owner's Falconer capture (`Models\\blackha11.i3d`, civilian `civil52`, hit type 5, damage 101) showed that the old grip engaged at 0.86 s. Tommy's hands were still reaching inward until 1.41 s. The head moved 0.696 m toward the open door during that reach. The grip released at 2.13 s during the fast outward stroke. Over the next 80 ms the pelvis travelled horizontally at 2.71 m/s and it moved another 0.736 m out from the car before settling. The capture field `coat` is a material point on one rigid trunk segment. The mod has no independent clothing simulation.

Measure hand movement across the door in the model frame, take up the grip after an inward reach turns outward, and support the driver as the outward stroke slows and reverses. On release, contact with Tommy stays filtered until a physics step finds no overlap between his collision shapes and the driver's body. Subsequent contact with him is handled normally. The frame comes from the vehicle model and also works before its collision mesh is ready. The regression in `tests/check_falconer_pull.py` checks head movement before the hands withdraw, grip proximity, horizontal release speed, outward travel and the final position of the torso and feet. The owner's capture fails its inward-reach check.

Validation: `build/driver-audit/falconer-015-contact/` contains four Falconer and four Bolt V8 Touring captures split equally between 1.0 and 1.2. All eight passed their capture checks and the two labs each passed 12 gameplay assertions. On the Falconer the head moved 4–5 mm outward during the reach. Horizontal pelvis speed over the first 80 ms after release was 0.37–0.70 m/s; remaining outward travel was 0.19–0.30 m. The separate world-step regression passed. The owner installation in `W:/Mafia10Fixes` matches the tested DLL (SHA-256 `e9b84929d2f6bf1871fcae39373a0f225813c6edc22275db3cf43e0d04b41f83`). Previous files are in `build/driver-audit/owner-before-015-20261119-210331/`. The running game was left open on its existing generation.

### 2026-11-19 - Traffic occupant death before carjacking

The owner's 1.0 session (PID 14512, ragdoll generation 1, version 0.1.4) distinguishes two events. The traffic car at `0x2506FDB8` received bullet hits at session times 1587.4, 1592.3 and 1593.0 s. Its live traffic record still held a driver model and the car's native dead-driver flag (+0x2071) was 1. No human-hit event for this occupant appeared in that interval. In an earlier extraction, bullet hits on car `0x2511A3A0` at 1549.5 s preceded the human's type 5, damage 101 event at 1550.6 s; the ragdoll started when the human event arrived.

The native traffic occupant hit handler (1.0 0x506C00, 1.2 0x4BADD0) selects the occupant model, assigns `smrt auto ridic01.I3D`, advances the animation to its end and marks the driver dead on the car. It does not call the normal human hit handler there. The 0.1.5 pull tests use a seated human actor and cover the later extraction; they do not exercise shooting a traffic occupant before conversion. No runtime change was made for this finding.

### 2026-11-19 - Transport occupants at death (0.1.6)

Capture the native traffic model before the occupant death handler advances its animation. A hit on the car frame alone leaves the occupant alone. The driver's native death flag also matters when traffic recycles a car and model in place. If the driver becomes a human actor with the same model during extraction, transfer the physical body and its seat constraint.

On both builds S_rail_human::Kill (1.2 0x484230, 1.0 0x4D5160) supplies the person and the railway. Its inline driver is also in the passenger roster. Keep the model through the death clip (state 17) and its completion (passenger 18, driver 20). The stock tram driver stands. Use the actual thigh pose to distinguish standing from sitting. Each stock carriage has a private walking grid of oriented boxes, including the rear car of the elevated train. Use those boxes in the carriage's own frame and constrain only seated pelvises. The solver creates the seat before its first collision step and filters out other vehicles' cabins.

Both windowed city freeride labs passed `tests/check_transport_occupants.py` on the installed binary. The test exercises the two native kill handlers and samples the neck after the world is drawn. All four bodies (traffic driver, tram driver, tram passenger and rear-car train passenger) were still simulated more than three seconds after death. Separate shot-queue trials registered kills on traffic drivers, tram drivers, tram passengers and rear-car passengers on both builds. On 1.2 the traffic fixture fired through a visible driver model in a traffic-controlled vehicle. Moving-carriage sampling included a rear car travelling over 40 m with the passenger aboard. Visual assessment is the owner's.

Both labs passed the Falconer and Bolt V8 Touring extraction checks, including Tommy taking the seat and driving away. Each pull recorded 255 ticks. Both capture analyzers passed, as did the world-step regression. Captures are in `build/driver-audit/transport-016-pull-regression/`. The owner's `W:/Mafia10Fixes` installation matches the tested DLL (SHA-256 `939182cd0a5530d26e47b5cf86c691b7278a231530bfa43dadbf07e2e1eb1389`). Its previous files are in `build/driver-audit/owner-before-016-20261119-213201/`.

### 2026-11-19 - Rail cabin surfaces and bullet contacts (0.1.7)

The owner's 1.0 tram had four simulated bodies. Three passengers still held their heads almost directly above their pelvises after 25 seconds. The walking grid places tall invisible side boxes along the benches, and the car seat constraint kept seated pelvises in place. Rail bodies now use the posed carriage model with free pelvises and passive joints. For a rear carriage, read that carriage's own model and update the transforms and visibility of its visual parts. In a four-person tram trial on each build the standing driver's hip fell from 1.65 m to 0.73 m above the carriage origin; some passengers settled on the bench and others fell toward the floor.

During a fatal shot the native vehicle Hit identifies the occupant model. For dead riders the native dynamic ray can return empty even through the centre of a physical body. TickShoot's return from collRayTest (1.2 0x5A935C, 1.0 0x5E4CAC) supplies the travelled segment. Limit it to the static impact and check the carriage mesh from the bullet's origin so the floor can block a shot across successive frames. Impulses go to the first intersected body part.

Both windowed freeride labs passed `tests/check_transport_occupants.py`. In each, shots from the aisle registered one local impulse per shot on the tram driver, a passenger and a rear-car train passenger. Shots at those targets from under the floor registered zero. Separate native shot-queue trials confirmed a lethal shot and impulse on all three roles in both builds. All pose measurements come from the game and Jolt; visual assessment is the owner's.

The DLL in both labs and `W:/Mafia10Fixes` has SHA-256 `739b119e6f4a389ae81a07421649b6361b587f141a79985a03a147c180883ba1`. Owner rollback files are in `build/driver-audit/owner-before-017-20261119-220307/`.

### 2026-11-19 - Shared passive joint resistance (0.1.8)

The owner's 1.0 log showed the tram driver and three passengers on the same carriage in 0.1.7. The reported bench pose left the head unsupported. Rail occupants had zero friction torque in every joint. All bodies still had angular drag in world space. A car driver's neck also had a separate position motor while Tommy held the driver.

Every passive ragdoll now uses the same anatomical settings for each joint. Jolt resists the child body's rotation relative to its parent. Hinges use rotation about their allowed axis. The neck has very little dry friction and a velocity-dependent torque. The spine and hips have higher dry friction to support the trunk. A hand grip applies its load to the driver's trunk, with the neck following the ordinary joint law.

In the isolated Jolt regression the torso support is fixed and the 6 kg head hangs under gravity. Give it a single 2 N s transverse impulse and disable sleeping. With the old rail resistance, maximum deflection between three and four seconds was 12.09 degrees. The shared neck settings gave 0.20 degrees at both 30 and 120 Hz. The initial excursion was 7.41 and 5.73 degrees respectively. These are solver measurements, not an angle measured from the owner's screen.

Both builds passed the Falconer and Bolt V8 Touring extraction captures in `build/driver-audit/passive-joints-018-anatomy/`. The first tuning allowed the head to move 15 to 17 cm towards the door before Tommy grasped the driver in the Falconer. With the shared spine and hip settings the same reach measured 1.1 to 1.3 cm. Both vehicles passed their capture analyzers and Tommy could take the seat and drive away in both builds.

The final DLL passed the transport occupant regression and all 34 lying-pose anatomy checks on each game build. After five seconds in separate stationary tram trials, the passengers' necks measured 0.77 to 1.40 m above the carriage origin, from starting heights of 1.78 to 1.79 m. Both standing drivers stayed near the controls in those trials. The pendulum test isolates the bench-edge condition; the exact pose in the owner's session was not replayed.

The owner installation in `W:/Mafia10Fixes` and both lab DLLs match SHA-256 `c94188de3059bae58baa532a3f8e214d28f35e5bd76bfb64c34fea849993cd93`. Previous owner files are in `build/driver-audit/owner-before-018-20261119-222127/`.

### 2026-11-19 - Passenger ejection and street contact (0.1.9)

In the owner's running 1.0 game on 0.1.8, passenger `0x1996E200` from tram `0x0F7682B0` had a pelvis at Y = -3955.105 m. The other four ragdolls in the same tram were at Y = -4.62 to -4.87 m. Both the broad-phase filter and the layer-pair filter excluded static scenery for every vehicle occupant. A loose passenger also kept the original carriage association after leaving through a door.

Occupant parts now contact static scenery throughout ejection. A hand or foot can reach the pavement while the pelvis remains inside. Before updating the carriage pose, a loose body leaves the cabin collision layer once all 15 part bounds clear the visual mesh bounds in carriage coordinates. The transition keeps the existing body transforms and velocities. The original roster still owns its visual model. A carriage jump only carries bodies still associated with that carriage.

Both windowed freeride labs reproduced the fall on 0.1.8 with a native passenger initially outside the tram. On 0.1.9 the doorway fixture starts the native passenger overlapping the carriage and fires live projectiles. Six hits (1.0) and seven hits (1.2) pushed the tested passengers clear. After five seconds their pelvises were 0.47 m and 0.21 m above the street respectively. Both bodies accepted a subsequent hit. Bodies still inside travelled 12 m with a moving carriage on each build. The static-floor regression in `tests/world_step.cpp` keeps the test limb on the occupant layer for the entire fall and checks the resting height.

The repeatable live regression `tests/check_rail_exit.py` aligns the hips at the tram edge for either seated pose before shooting. It passed twice per build, with the pelvis resting 0.14 to 0.23 m above the street. The native transport occupant regression passed on both builds. The Falconer and Bolt V8 Touring passed their gameplay and capture checks (`build/driver-audit/rail-exit-019/`).

The installed DLLs in both labs and `W:/Mafia10Fixes` match SHA-256 `8a966101479d27be6827bb21f5389b19f768e82072007ee723dc7f1397b0a624`. Previous owner files are in `build/driver-audit/owner-before-019-20261119-223359/`.

### 2026-11-20 - Driver footwell placement and two-hand support (0.1.10)

The [0.1.10 release notes](RELEASE-0.1.10.md) cover changes since the previous public release, 0.1.0. All eight saved extraction captures passed again at packaging time. Both archives carry the lab-tested DLL. The clean bundle matches the public MML 0.1 base file for file, with the host moved to `scripts/`. The smaller archive owns five files under `mml/mods/ragdoll/`.

The owner's ambulance capture showed a foot 0.46 m inside the outer wheel line after release. On the same vehicle in both labs the old seat-back correction shifted the whole skeleton forward by 0.16 m. Before Tommy even reached in, the shin penetrated the cabin by up to 0.074 m. During the pull the shin and foot reported opposite normals on the same panel. Moving the grip from the pelvis to the abdomen still left a foot inside on both builds.

When fitting a trunk to the backrest, test the displaced leg shapes against the actual cabin. Keep the original leg pose if it fits within the solver's contact tolerance. An obstructed leg uses a two-link hip-to-ankle solve in its existing knee bend plane. Evaluate the thigh, shin and shoe together against the seat and footwell, choosing the smallest combined overlap and shoe displacement. This runs when attaching the seat. At grasp the mod records the line between Tommy's hands in the torso's local frame. Changes to that line apply bounded restoring torque through the hand span. The body can roll around it and retains its momentum at release.

A separate capture with the mod unloaded confirmed that the native victim track turns the legs and carries the pelvis about 2.5 m out from the ambulance seat. Guiding the shins from that track did not resolve an initially embedded foot. The installed implementation keeps the legs dynamic throughout the pull. The regression in `tests/check_ambulance_pull.py` checks shin penetration before grasp, hand tracking, both feet clearing the wheel line, release height and head motion after drawing.

The final windowed 1.0 and 1.2 runs in `build/driver-audit/pull-footwell-validated/` each passed 12 gameplay assertions. All eight normal-speed captures (two ambulance pulls plus a Falconer and a Bolt V8 Touring per build) passed their vehicle-specific regression. In the four ambulance pulls the closest foot or torso ended 0.22 to 0.48 m beyond the outer wheel line. The fitted leg shapes began with 0.085 and 0.055 m of overlap on the two sides, reduced below 0.001 m. During the grip the 95th percentile of the drawn face's three-tick residual was 0.0024 to 0.0025 m. The original owner capture fails the shin-penetration check. These lab runs used spawned seated people and the native Action interaction.

The tested DLL matches the installed file in `W:/Mafia10Fixes` (SHA-256 `500a76cdfdfa5b93a290fd95f53894461a734ccbe4710ffe772d9462d80349d1`). Previous owner files are in `build/driver-audit/owner-before-01010-20261120-202558/`.

Additional live-traffic captures are in `build/driver-audit/pull-traffic-01010b/`. Both native dead drivers transferred into the carjack and both pulls completed. On the 1.0 roadster (`forVro12`) one foot rested against the car, 0.037 m inboard of the tyre line. On the 1.2 truck (`fordtru10`) the feet cleared the truck, but the torso lagged up to 0.143 m behind the hands and the chest briefly reached 10.09 m/s. Fresh truck fixtures reproduced 0.15–0.16 m lag on both versions. In the geometry capture the pelvis encountered the fixed side of `Object01`, triangles 96 and 221, just aft of the opening. A higher initial seat fit and a grasp farther up the trunk did not remove the obstruction. A laboratory route shifted the grip forward 0.24–0.28 m through the opening and reduced lag, but separated it from the stock wrists and failed the landing check on 1.2. Those experiments were left out of 0.1.10. Further work on the truck needs to fit Tommy’s reach and the driver’s path to the same opening and measure the drawn wrists against the physical contact.

### 2026-11-21 - Where Tommy takes hold in 0.1.10

At the first recorded grip sample in the eight validated pulls, the wrist midpoint on the Falconer was 46–47 cm below the driver's physical chest centre. The constraint point was 7 cm above the pelvis centre on both builds. The wrists were 31 cm below the chest centre on the ambulance and 25 cm below it on the Bolt V8 Touring. These are vertical differences from `pull-footwell-validated`, measured before the gap to the hands was taken up. The capture does not record which trunk segment won the nearest-surface test.

For a preliminary reach estimate, compare the Falconer grip sample on each build to the native paired-animation sample in `native-pair-probe-1` with the smallest maximum left/right wrist position difference (about 4 cm). Both arms measured 58 cm from shoulder through elbow to wrist. The left shoulder was 64 cm from the ragdoll chest centre and the right shoulder 45–46 cm. These samples come from separate runs. A chest-grip prototype should test two reachable points on the near chest surface in the same frame, preserve arm lengths and elbow bend, and measure the drawn wrists against the physical contacts through release.

### 2026-11-21 - Traffic driver identity and the chest-grip prototype (0.1.11)

The owner's 1.0 log showed a traffic driver dying at 08:24:13 and another ragdoll starting from rest on a human in the same car at 08:24:14.923. Earlier traffic tests established that the pull finished. They never checked whether the original body survived. The ordinary seated-human fixture skips this transition entirely.

In both executables, `C_human::Do_ThrowCocotFromCar` duplicates the model returned by `C_traffic_car::Corovacka`. Immediately after duplication (1.2 at 0x5882B9, 1.0 at 0x4A8829), record the exact source, clone and car. Match the clone and its seat car during the synthetic lethal hit in that tick. Rebind the existing Jolt ragdoll to the clone's skeleton before drawing. Its rigid bodies, velocities, joints, seat and serial survive.

`tests/check_traffic_pull.py` takes a live traffic driver, invokes the native occupant death handler, waits for the actual car to stop, reads its driver-door approach track, and uses the normal Action interaction. It compares the original serial, pelvis, head and drawn head with the first extraction frame. Both pulls completed. The physical shift was at most 1 mm. Drawn head displacement was 6 mm on 1.0 (`forade11`) and 17 mm on 1.2 (`fordtru10`). Captures are in `build/driver-audit/chest-ik-traffic/*-action.json`.

Tommy now aims at two points on the driver's physical upper chest, using a spine and clavicle adjustment and a two-link solve for each arm. The draw pass records the wrists and restores the native animation afterward. The grip uses the same chest surface and accounts for reach and overhead cabin clearance. In six stationary seated-human captures (Falconer, ambulance and Bolt V8 Touring on both builds), maximum wrist-to-contact error while holding was 0.4 mm. All 18 gameplay assertions passed. In the 1.0 ambulance capture one shoe still rested 0.175 m inside the wheel line. See `build/driver-audit/chest-ik-validated/`.

The traffic traces distinguish model replacement from a later lurch at grasp. The left wrist was still 0.26 m short immediately before grasp on the 1.0 car and 0.47 m short on the 1.2 truck. The truck chest then moved 0.23 m in the first held frame as the target was projected into reach. The 1.0 traffic car also retained a foot in the doorway. Further work on the pull should use measured hand contact to engage the grip, adapt Tommy's approach to the seated pose and keep the anchor continuous at engagement. Check both traffic and seated-human captures.

A second Action run with `foraro13` on both builds preserved both drivers across promotion. The 1.2 driver was extracted (3 mm physical shift and 9 mm drawn head shift at promotion). On 1.0 the driver had settled across the cabin before the pull. At 1.2 seconds into the animation the chest was 1.05 m on the opposite side of the car's centreline and the native wrist midpoint was 0.30 m on Tommy's side. No grip formed. This is a separate failure from recreating the body. The two repeat traces are in `build/driver-audit/chest-ik-traffic/*-action-repeat.json`.

Installed this local test build in `W:/Mafia10Fixes`. The installed and both lab DLLs have SHA-256 `ba979b52a85c163ab5171232a95d872279f3b723b7ded7e27b00488307886062`. The previous owner files are in `build/driver-audit/owner-before-chest-ik-0111/`.

## 2026-11-21 — Two-handed driver grips (0.1.12)

In the owner's `pontfor11` capture the chest jumped 0.416 m at engagement. The pelvis was 0.49 m closer to the driver door. In `chemafor12` both hands had already arrived when the pull began, but chest travel later reached 0.067 m in 16 ms. The two captures are `build/driver-audit/owner-pull-2186.json` and `owner-pull-5586.json`.

Use the same spine, clavicle and arm reach calculation for drawing and for physical contact. Corrected the rotation direction for LS3D row vectors. Only ribcage, waist, hips and the upper half of each thigh supply paired contact points. The load starts on the existing surface after both hands reach it, stays on those material points and follows the pull with limited acceleration. The trace records each wrist, its own contact point and the selected part.

On 1.0 and 1.2, the cross-seat regression reproduced the owner's pose with the chest 0.49 m farther into the cabin. Both runs selected the pelvis. Chest displacement was under 0.4 mm in the first held frame, and the chest, pelvis and both feet cleared the driver's wheel line. Eight more runs covered the Falconer, `chemafor12`, ambulance and Bolt V8 Touring. All 24 gameplay checks passed. The ten captures also passed the wrist, grip spacing and grip travel checks. See `build/driver-audit/adaptive-grip-a/c-cross-*.json` and `adaptive-grip-c/`.

Traffic still has two distinct limits. On 1.0 the best simultaneous wrist contact in the `forade11` trace was 9 cm short, so no grip formed. On 1.2 the `fordtru10` driver retained the original body and was held at the pelvis for 0.62 s, but the final chest, pelvis and feet were inside the wheel line. A successful two-hand grip alone does not prove extraction. Keep these traces for work on Tommy's approach and the loaded portion of the pull.

Installed DLL SHA-256 `6372f34295b9894261df930c34daf8bf4a8b9e7f77e70e8a26f702dee9a42945` in `W:/Mafia10Fixes`. The previous files are in `build/driver-audit/owner-before-adaptive-grip-0112/`.

## 2026-11-21 — Bullet impact (0.1.13)

The default impulse per damage point rose from 1 to 2 N s. The per-shot cap rose from 120 to 240 N s and the local speed allowance from 8 to 16 m/s. The native hit handler distinguishes bullets from other blows, including when carrying recent hits into a new ragdoll. Traffic and railway occupants use the same shot settings. A native projectile to each palm in both windowed labs gave a measured local forearm velocity change of 8.0 m/s on 0.1.12 and 16.0 m/s on 0.1.13. All four shots hit the matching forearm on each build pair. The owner game loaded 0.1.13 as generation 4 in the running process.

## 2026-11-21 — Shots at exposed railway occupants (0.1.14)

On 0.1.13 a real shot through a driver's head hit a second target placed 0.65 m behind it in both builds. The rail-body test skipped the entire stretch whenever the native moving-object ray returned a primitive. At the existing TickShoot hook (1.2 0x5A935C, 1.0 0x5E4CAC), both executables pass the native hit position at ESP+B0. Clip the rail-body test to that point and the static impact, then terminate a body-first shot through the game's range check. The frame caches the endpoint at ESP+BC and the squared range at ESP+14C. This prevents a second physical hit farther down the same shot.

In both windowed builds, `tests/check_rail_exit.py --driver-window` checked both target orders. Only the nearer target received the impulse. A separate shot from the street towards the tram struck the driver's head 1.53–1.54 m from the carriage centreline. The ejection test also hit a passenger's head on the street after it separated from the tram. The transport suite confirmed that the carriage floor still blocks shots at a driver, a tram passenger and a rear train passenger. Its first run in the small city stopped at a traffic driver's drawn-neck tolerance before testing shots. The full run in the standard city passed on both builds.

The owner game hot-loaded 0.1.14 as generation 5 in PID 6896. DLL SHA-256 is `91db8e0a989f62caea2ca188bd467d04457de6f8922702b3b7dee15df79c668a`.

### Owner report of unusual elbow travel during a pull

The 09:48:34 traffic carjack used `ForAcou13.i3d` and kept body 5800. The original 255-sample trace is archived locally in `build/driver-audit/owner-elbow-5800-5e74adfa.json`. All 57 held samples use the pelvis, with maximum wrist-to-contact distance below 0.4 mm. At 2.368 s the grip was already open while the IK weight was still 1.0. Over the next 176 ms the drawn right wrist travelled 0.620 m along its path. The recorded native right wrist travelled 0.166 m in that interval. The maximum separation was 0.426 m at 2.400 s. These are wrist measurements. This trace lacks Tommy's shoulders and elbows, so it cannot establish which elbow deviated or its trajectory. A future capture for this question should record the native and drawn shoulder, elbow and wrist together on the same frames of the actual interaction.

## 2026-11-21 — Arm recovery and detachable headwear (0.1.15)

The arm solver transports the animated bend plane with the shoulder-to-wrist axis. After contact ends, it applies the last local joint corrections to the continuing native animation and decays them over a duration derived from the reach distance. Both arms and the upper spine recover together, independently of the released driver. Each rendered sample records shoulders, elbows and wrists before and after IK. The analysis reports the time and speed of the largest elbow correction by phase and side. The latest capture and its two predecessors use `driver-pull.json`, `.prev` and `.prev2`.

In both windowed labs an intermediate fixed-duration crossfade moved the right wrist 0.68–0.69 m over the first 176 ms of recovery and the peak speed of the elbow correction relative to the shoulder reached 2.91 m/s. In the final ForAcou13 runs the right wrist travelled 0.333–0.334 m over that window, with peak elbow correction speed 1.17 m/s. Each capture contained 255 ticks. Both held wrists stayed within 0.5 mm of the contact points. The driver landed at the door, Tommy took the seat and the driver stayed on the street when the car moved. These captures used a chest grip, while the owner's archived interaction used a pelvis grip.

The mod reads installed 4DS character files, identifies headwear by material and checks the full-detail faces against the neck's rigid weights. Some distant models weight the same material to the chest. The derived character uses the original rigid hat as a separate neck visual at all distances, and the detached prop uses the same triangles, UVs and materials. The mod registers generated files from its private data directory with the loader. Existing file overrides from other mods take precedence at preparation. Unsupported layouts and models without identifiable headwear keep their original geometry. A model Mafia cached before a hot load gains the new visual when its file is next loaded.

On both builds 114 stock models passed conversion. `tests/check_headwear.py` checked two civil15 instances, two TommyHAT instances and bareheaded Tommy in each lab. Only the selected wearer's visual switched off. Its matching physical world prop travelled 1.53–1.61 m and the bare model produced no prop. A zero-velocity physical prop initially slept in the air. A stationary hat now starts with the first gravity step. Moving hats inherit the head velocity at the hat centre, including the contribution from head rotation. The owner DLL is `5df5b51ead3ead66fb4f2ed90dd71f546eaaf755f4d121f652f21b858e9d325f`.

The final blackha11 and forvto11 runs also passed all three gameplay checks in both labs. Together with ForAcou13 these are six extractions. The three on-disk trace generations were present after consecutive pulls. The owner's existing 1.0 process (PID 6896) hot-loaded generation 6 at 10:23:50, prepared 114 models and loaded the same DLL hash as the labs.

### Open crown after a hat falls

The owner's screenshot was saved at 10:25:47. The preceding detachments were freegang01 at 10:25:10 and civil19 at 10:25:26. The screenshot does not identify an actor. Compared the original A2.dta meshes with the generated wearer and prop in the owner's installation. At full detail all 62 civil19 face triangles (COBL10.BMP) remain in the wearer with identical indices and vertices. Only the 54 CKLB05M.BMP triangles move to the prop. All eight vertices of the open upper face boundary coincide with the original hat boundary. A vertical ray through the centre of that opening crosses only the outside of the hat. Freegang01 also has an open crown and retains all 279 ENEMY02K.BMP triangles. On civil19 a possible repair is to transplant the missing scalp surface from a bareheaded stock model. Civil34, civil42 and civil56 use the same face texture and have 84 face triangles and no open upper boundary. Matching the seam and UVs requires a separate implementation and validation.

## 2026-11-21 — Closed crowns under detachable hats (0.1.16)

The model converter finds the open skin boundary beneath the brim, follows the wearer's outline and builds a crown using its face material. The added surface is fitted inside the corresponding stock hat, with the seam attached to the original vertices. It reuses spare rigid vertices on the same bone and excludes vertices touched by facial morphs. The worn hat keeps its native distance levels. A cached 0.1.15 wearer keeps its hat until Mafia reloads the character model. The world prop still uses the full-detail hat.

Both windowed labs registered 114 wearers. The independent skin test found upward-facing skin at five points inside the crown on all 212 native detail levels in each build. A comparison with each build's original assets found 187 repaired levels and 25 already closed. All surviving body triangles retained their original indices and vertex data. Eight models shared headwear materials with distant hands. All 112 hand triangles in those groups were preserved. Tests also compare the distant hand geometry against the game's own files.

In each lab two copies of each of civil19, freegang01, TommyHAT, pauliecoathat and czena08 were spawned together. Only the struck wearer's hat detached, and each physical hat moved at least 1.50 m in the final run. Bareheaded Tommy produced no hat. These are geometry and gameplay checks. They do not assess the appearance of hair on every face atlas.

The owner's 1.0 process hot-loaded 0.1.16 at 10:49:19 and prepared all 114 models. The installed DLL and the live DLL in the subsequent freeride session both have SHA-256 `dcaf20de80e7c5cb97074af7c6f871e34a981653aae5058e45b314b467a34f36`.

## 2026-11-21 — Hat retention and lining (0.1.17)

The fit tracks the simulated crown's point velocity. Gravity relative to crown acceleration loads the hat sideways or lifts it. Pressure into the head increases lateral grip. A damped fit returns toward its seat during small disturbances. Four centimetres of accumulated slip releases the hat. Its world placement comes from the current physical neck and the worn visual's local transform. The prop inherits head point velocity plus relative slip. Each release records ragdoll age, head orientation, slip, position and velocity.

The detached prop has an inward-facing shell with reversed normals and stitched open edges. A shared 64 × 64 opaque cloth texture includes a dark sweatband. The original exterior and character models are unchanged from 0.1.16. Versioned prop names bypass old cached geometry and work with already loaded 0.1.16 wearers.

In both windowed labs all 114 registered props passed the interior triangle test and all 212 wearer detail levels passed the crown tests. Civil19, freegang01, TommyHAT, pauliecoathat and czena08 kept their hats on activation and released during the fall after 0.544–0.624 s across ten trials. Matching bystanders kept their hats and bareheaded Tommy produced no prop. From below, civil19, freegang01 and TommyHAT covered the sky through the opening in each build. The archived civil19 screenshot shows the brim, inner wall and crown. The fit regression passed at 20, 30, 60 and 144 Hz for upright travel, a steady 30-degree lean, free fall, inversion and a lateral jolt.

The owner's 1.0 game hot-loaded generation 2 of 0.1.17 at 11:01:16, prepared 114 wearers and logged a civil17 hat releasing after 0.197 s. The installed and live DLL hash is `39c3d80d57749c9ad8bf59390c28dd36f9fafe8cc897bbbaf4fd5c7cc721fbc1`.

## 2026-11-21 — Carry the hat through the impact (0.1.18)

The owner's 0.1.17 log included a release at 0.096 s. A truck moving at 18 m/s reproduced the complaint in the 1.0 lab: the hat released at 0.160 s with forward velocity −0.529 m/s. The previous free-slip velocity could cancel the motion of the attached visual. The band now resists lateral acceleration and must lift over the crown. The fit compares movement of the mount with movement of the torso and waits for clearance from vehicle contacts and the native vehicle collision shapes.

The launch velocity is measured at the actual mounting point over recent physics ticks. This includes rotational travel and position corrections from the solver. Intermediate tests with instantaneous velocities or a release inside vehicle collision could still leave a prop behind. The regression now tracks the independent prop through the game world.

In the final 18 m/s truck runs the hat was first observed detached 27.31 m forward in 1.0 and 24.35 m in 1.2, then travelled another 5.99 m and 9.19 m respectively during observation. Both labs also passed the five ordinary fall cases, bystander independence, bareheaded control, and mesh tests. The fit tests passed at 20, 30, 60 and 144 Hz. Owner installation SHA-256: `df5a38c4095376df90a251578f4a593ad58ebf4dd5130bc033ee029802423cac`.

## 2026-11-21 — Release during the impact (0.1.19)

0.1.18 held the hat through any vehicle contact with the wearer, even at the legs. The fit also limited lifting speed and required head velocity to approach torso velocity. The owner's civil15 release at age 1.248 s recorded almost zero forward motion. The log alone does not identify the first ground contact.

The axial load and lateral tipping moment now drive a damped band directly. The model estimates the effective seating depth as 60% of the stock shell height and uses the ratio of height to narrower horizontal span for leverage. Those values approximate a band in meshes that lack a separately modelled fit. Only vehicle geometry at the hat itself can delay creating the native prop. Motion at the mounting point supplies its launch velocity.

Both windowed labs passed the mesh, ordinary fall and moving truck regressions. In the 18 m/s truck trials the release age was 0.528 s on 1.0 and 0.496 s on 1.2. The newly independent hats travelled a further 22.26 and 26.50 m along the truck path after first observation. A sustained gentle acceleration, free fall, inversion and a harder lateral shove were also checked at four frame rates. Owner installation SHA-256 `e50037bb9e540e0518ef26c4a1f0b1d687fb26dafc94b14e5255a30594fceaa0`.

## 2026-11-21 — Restore hats on recycled traffic models (0.1.20)

A hidden worn frame can survive despawn. Detached hats now track the traffic element, its model and death state. Losing the active element/model pair or recycling a dead slot as a living pedestrian restores the watched frame and retires the world prop. A living knockdown can recover with the hat still off. Native frame destruction still retires the prop without touching a released frame.

In two windowed 1.0 trials a 400 m departure and return led to the same traffic slot, model and hat frame reappearing alive and visible. Both builds removed the old prop after departure. In 1.2 the natural run did not return the same slot during observation. A controlled restoration of the dead pedestrian's health on the same active slot restored the exact hidden frame and removed the prop in both builds. The owner's installed DLL SHA-256 is `bdf38752fd1805f9dd075d465a9ab39eaa7cbcbf9b1fe1241904231495b25c2b`.

## 2026-11-21 — Loose hats in the ragdoll world (0.1.21)

Loose hats now use a 220 g Jolt body with continuous collision detection and a rounded core approximating the crown. The brim beyond that core is visual. The same body meets ragdolls, scenery and vehicles. The native prop is used for rendering, and removing a pooled pedestrian's old hat retires both the prop and the physics body.

The existing bullet stretch checks the hat against the native hit limit and nearer ragdoll geometry. A bullet through a hat transfers 0.003 Ns per damage point up to 0.30 Ns, applied at the hit point. The bullet continues onwards. Both windowed labs logged actual hat/ragdoll contacts and 0.084 Ns per test shot. The successful horizontal shots moved the resting hat by 5.7 cm on 1.0 and 2.6 cm on 1.2. The five-wearer, bareheaded, mesh and truck regressions also passed. Owner installation SHA-256 `f29e2bc6bbfd5dfa8647898454c27310f4ba07b444d8f534398ec33376b4d710`.

## 2026-11-21 — Hat drag and foot contact (0.1.22)

Loose hats now keep the existing animated contact capsules active for walkers nearby. Shoes can push the light body through Jolt's ordinary contact. The separate corpse contact solver is bypassed for hats.

Quadratic drag dissipates speed during travel, with an effective coefficient of 0.32 per metre. Each bullet now imparts 0.002 Ns per damage point, capped at 0.12 Ns. In the final windowed labs Tommy's walk moved the hat 0.089 m on 1.0 and 0.139 m on 1.2. A standard test shot transferred 0.056 Ns. The observed shot displacement was 0.197 m on 1.0 and 0.018 m on 1.2. A truck that keeps driving can push the hat again. When the truck was stopped after release, the hat travelled another 2.0 m on both builds.

The owner's game hot-loaded 0.1.22 at 11:58:57.912, generation 6. DLL SHA-256 `66959fa962d8c3fabbad441b70a52e5449d87dda30654a70d6b4afcd80a0d8bf`.

## 2026-11-21 — Native ground support for loose hats (0.1.23)

Loose hats now contribute their own local scenery focus while moving. A native static collision query also checks the descending path and uses the rotated core's extent along the support normal. If the Jolt pose penetrates that support, the hat is moved out along the normal and its inward velocity is removed. Water faces and steep sides do not count as floor support. Normal hat-body contacts stay in Jolt.

The windowed labs logged native support corrections up to 0.052 m. Five wearer tests on each build checked the final hat height against the native ground. The shot and walking checks passed, and the truck hats moved a further 2.93 m on 1.0 and 2.91 m on 1.2 after release. The owner's specific through-ground occurrence had no trajectory capture. Installed DLL SHA-256 `d0aabae638cc1fb7fbbc03e5daeab2d1230cd717822922bc43c4ececa936dc51`.

## 2026-11-21 — Match loose headwear to the rendered mesh (0.1.24)

The converter retains the same model-space triangles it writes into the detached visual. Bullet stretches test those triangles on both sides, including the brim and lining. The rigid body uses a cached convex hull of the same vertices. Native floor support measures the furthest rendered vertex along the floor normal. The convex hull still spans the hollow interior.

At release a narrow-phase overlap query resolves penetrations against adjacent geometry and the wearer. The correction must fit within the radius of the hat. If the new pose is still obstructed, the visual stays attached until it can transfer cleanly. This removes forced solver ejection at spawn. It does not prove all angular movement beside an already detached body has been eliminated.

The two final lab runs confirmed bullet impulses on outer visible triangles in the log. Both verified five low points per resting hat against the native floor, along with the walking and truck checks. The tested allowance for resting mesh penetration was 25 mm. Owner installation SHA-256 `7466815908e2f95a225aab3693a8034be3a881296cc00e89d46933fe1e206ab7`.

## 2026-11-21 — Resolve bullet hits at the hat (0.1.25)

The owner saw the asphalt effect behind the target even though the 0.1.24 log showed dozens of hat impulses. The hat hit previously left the projectile and precomputed static impact intact. The nearest hat contact now ends the projectile through the same native path used for a rail occupant. A floor-supported hat redirects the compressive component into a bounded tip and rebound so a shot from above has a visible effect.

Both windowed builds resolved six of six shots at triangle centres toward the rim, with a single impulse per shot. A control shot beside the hat exercised the native static-impact branch at 5E5975 (1.0) and 5AA025 (1.2). Confirmed hat hits never entered that branch. The host's BULLET_HIT event can still report the precomputed asphalt impact before the game's ray call returns to the mod hook. The test observes the later native effects branch directly. Over the first 200 ms the hat moved 0.8–2.6 cm on 1.0 and 1.8–8.8 cm on 1.2. Owner installation SHA-256 `08e9ee7e7c41b40ac7bc3ca5f042afe1721ce6d09e30dd56692cf8757eb45bc6`.

The repeated run also resolved all six shots on each build. The walking check uses its own wearer so repeated bullet impacts cannot move its fixture out of reach. The full rerun passed both builds. The owner process hot-loaded generation 9 at 13:10:57.723, and the live DLL matched the installed hash.

## 2026-11-21 — Visible rebound from a hat on the ground (0.1.26)

The owner's 0.1.25 log contained 16 consecutive detected hits on the ground-supported cap between 13:13:28 and 13:13:42. The earlier regression accepted a few millimetres of displacement. Supported impacts now apply the off-centre impulse at the struck triangle and set a bounded minimum outgoing velocity along the ground normal and tangent. Repeated shots do not add upward rebound to a hat already above that outgoing speed.

The lab checks alternate damage 28 and 50 and sample the position during the rise. All 12 direct shots registered once and preserved the native floor-effect suppression. Eleven rose 0.061–0.102 m with measured displacement up to 0.278 m. One registered impact rose only 0.002 m. Owner installation SHA-256 `1a3673f254de95757e72410a42373141445f276fe81b9ac10d14b94527456932`.

## 2026-11-21 — Brim depth clearance and double bullet response (0.1.27)

The rendered hat keeps a 4 mm gap along the native floor normal. The central plane and the lowest mesh vertices in each footprint quadrant supply the correction on uneven pavement. Bullet triangles use the corrected visible placement. The separation only adjusts rendering and its shot query. It leaves the sleeping Jolt body where it settled.

Bullet impulse, target rebound speed and target lateral speed have doubled. The ground query also checks for solid Jolt support beneath the hat if the native surface is out of range. In both windowed labs six of six aimed shots registered. On open ground the two fixture strengths produce up to 2.52 and 3.00 m/s of normal rebound, with observed peaks up to 0.342 m. Contact with another body can arrest the rise. Five resting models in each lab passed the positive-clearance check at five low mesh points. The owner's exact screenshot pose was not captured. Installed DLL SHA-256 `e7f444afae23af33f0b9129b4ced1a075c110091339e84075ceb2c3ec0e42618`.

## 2026-11-21 — Carry the hat through a close-range shot (0.1.28)

The owner's civil17 cap released at 0.144 s and contacted the falling ragdoll the next frame. The release sampled filtered travel, which could lag the immediate head impulse. Gunfire now feeds the measured forward velocity change into the fitted band's initial lift. Release blends the tracked motion with the current head point velocity along the shot and adds a small decaying separation component. Any pending bullet load waits alongside a ragdoll held for static scenery. The detached hat's collision and bullet hit paths are unchanged.

Both windowed labs used the game's native shot queue with eight pellets fired from 0.85 m. At 25 damage per pellet the hat released at 0.065 s on 1.0 and 0.064 s on 1.2, with 7.82 and 7.80 m/s along the shot. Measured forward travel was 2.04 and 3.36 m. The standalone fit regression passed. Owner installation SHA-256 `9ab7a566b8088310cd8b76437cdf68c659c26023202034cc5e3c9816a8c14fee`.

The full suite passed both labs, including the earlier ground, foot contact, truck and detached-hat shooting checks. The repeated close-range fixture measured 2.44 m and 2.93 m forward.

## 2026-11-21 — Lift and peel after a shot (0.1.29)

The owner's civil52 hat received 6.14 m/s in 0.1.28 and met its own wearer one frame later. The generic depenetration could choose a lateral displacement. Shot release now searches from the seated pose along the head axis with tilt and a small transverse displacement driven by the tangential impulse. The overlap query requires the new pose to be clear. The newly detached hull ignores only the original wearer's contact group while it leaves the margin used for speculative contacts. The query re-enables that collision after clearance or sleep.

Both windowed suites passed. The head-on civil17 and angled civil52 fixtures logged 0.111–0.114 m of axial lift and 0.009–0.011 m of lateral travel at release. The hat retained 5.87–6.86 m/s after separation and travelled 1.85–2.99 m along the shot. The angled fixture used the same stock model as the owner's report with starting health controlled to reach a lethal shot. Owner installation SHA-256 `b9c5d18b4557c2c8bbd7ecd3844dc58110305ae1b0e114a703c77e011c46758a`.

## 2026-11-21 — Measure and preserve hat carry through gunfire (0.1.30)

The latest two owner shots released the hats around 0.065 s. The former log captured release velocity only, including a downward component on civil53, and could not establish how far either hat travelled. The loosened band now stays coupled to the head as the trunk moves across the hat's scaled width along the shot. Measured axial opening also lets the hat escape when the trunk is obstructed. The detached hull inherits the wearer's motion and the band's separating speed along the head axis. The log records travel while worn, the first 32 physics frames of flight and up to four early contacts.

The standalone fit check and both windowed headwear suites passed. In four close-range eight-pellet fixtures, the torso travelled 0.279–0.303 m before release and the hat travelled 0.770–0.923 m forward over the next eight physics frames. The 1.0 head-on run hit static geometry about 0.31 s after separation. The checks cover two stock models and still leave the owner's exact shots for manual confirmation. Owner installation SHA-256 `673d3f999abc02b749053a41356b8c40fe03bd5354cc15dddcedf30b0588f26c`.

## 2026-11-21 — Carry a shot-loosened hat along the wearer's trajectory (0.1.31)

The owner reproduced the drop on civil15 after the live game confirmed 0.1.30. The hat stayed worn through 0.277 m of torso travel along the shot, then travelled only 0.095 m forward and 0.106 m down in the first eight steps. The logged torso moved diagonally at 2.52 m/s horizontally while the released hat had only 1.37 m/s horizontally in another direction. Static contacts were logged afterward, about 0.34 s into flight.

Release now transfers the wearer's measured horizontal translation along the torso's trajectory, keeping the crown's faster forward motion when it has one. Sideways and vertical components still come from the mounted point and the band's axial opening. The flight diagnostic uses the torso's direction and records all three velocities projected onto it. The standalone regression covers the slow-crown diagonal case.

Both windowed headwear suites passed. A running civil15 received a transverse native bullet Hit and its hat travelled 0.516–0.532 m along the wearer's path in the first eight steps. The four standing eight-pellet cases travelled 0.793–0.829 m over the same interval. The owner's exact shot geometry still needs an in-game retest. Owner installation SHA-256 `0b1fdbc2a2647253f8bf3da57f449c6fa00a3640a56d2cc2ab89d497fb05dd71`.

## 2026-11-21 — Exclude simulated hat visuals from static scenery (0.1.32)

On the owner's 0.1.31 civil12 shot, forward speed dropped from 5.34 m/s to zero after about 0.82 m of flight, roughly a metre above the street. Native static rays and 12 cm sweeps along the flight corridor found no obstacle on either build. A close-range eight-pellet fixture with civil12 at the reported location reproduced the stall in both labs. The Jolt contact record identified `rdhat_civil12_lined_prop1.hat`: the moving convex body had met its own rendered prop's triangles in the static layer. The visual cache can classify a fresh prop as stationary before it samples enough motion.

The prop and its descendant frame identities are registered at creation and removed with the physical hat. Scenery filters those identities before hashing or cooking the scene pieces. The dynamic hull continues to meet the rest of the scenery and other bodies. The flight contact log includes the collider's name and world contact point.

The new regression fires at civil12 on the same street and checks both sustained travel and the absence of static hat copies. In the focused run the hats travelled 1.10–1.26 m in 16 steps and 1.76–2.01 m in 32 steps. Before filtering, the same fixture stopped forward travel at 0.64–0.85 m. Owner installation SHA-256 `a99c44770cbe218314d8a7f5f9d0001ec1d9cd4392e3f564a3cefcfe95cb7c68`.

Both full headwear suites passed. The flight regression checks for continued motion between steps eight and sixteen to allow different initial pellet velocities. The running, walking, truck, and ground-shot checks also passed.

## 2026-11-21 — Unified headwear release (0.1.33)

A close-range civil17 report on 0.1.32 recorded 10.70 m/s at release from 5.48 m/s of tracked crown motion and an immediate 0.12 m axial displacement. The gunfire branch could use a peak head velocity and a different clearance pose from the fall and vehicle paths.

All ragdolls now use the same band, release velocity and collision checks. The band sees measured crown acceleration after scenery becomes available. Release preserves measured crown motion and the forward component of torso translation, adds the band's bounded opening speed and inherits head spin. The convex hull clears the wearer along the head axis before starting, and an external overlap defers release. The visual starts at the mounted pose and eases out the clearance offset over 50 ms. Contacts with the original wearer resume after the hull clears the speculative contact margin. Shot queries still use the drawn triangles.

The standalone fit regression and both full windowed headwear suites passed. The suites include a physical fall started without a hit, five wearer models, a bareheaded control, foot contact, twelve resolved shots against loose hats across both builds, and a moving truck. The truck fixture dispatches the game's vehicle hit through the loader's measured-contact service and advances the truck's real Jolt hull. In the full runs the cap was first observed 3.14–3.22 m forward of the initial wearer and travelled another 0.59–0.69 m forward. It also rebounded on the actual truck and wearer contacts in that test.

Three native eight-pellet shots per build, from 0.85 m, moved the loose hat 0.385–0.570 m in the first eight flight samples. The running civil15 bullet-hit fixture measured 0.503 m in both labs. The civil12 replay continued past the old stall point without a static contact against its own visual. The exact owner-controlled shots still lack a manual replay on this version. Both lab DLLs match the build at SHA-256 `48b267e6fb1132ea55dc51f0f326fc98f5d54915de3b6393acc46eb4e58ee43a`. Rollback files are in `../MafiaModLoader/build/hat-unified-0133/`.

Installed the verified 0.1.33 DLL, symbols and manifest in `W:/Mafia10Fixes` at the owner's request. The installed DLL matches the labs by SHA-256 and the local configuration matches its pre-install hash. The previous files are in `../MafiaModLoader/build/hat-unified-0133/owner-before/`. The open game (PID 28612) hot-reloaded 0.1.33 at 14:37:44.077 as generation 16, and its loaded DLL matched the installed hash.

## 2026-11-21 — Stronger fitted-band retention (0.1.34)

The owner reported that 0.1.33 shed hats too readily. In the owner log, some hats released with the torso nearly still and the head around its side. The shared band now subtracts friction proportional to inward axial load before applying the remaining sideways load to the rim. The band has higher initial grip, stiffness and damping. Gunfire, vehicle hits and falls still use the same release path.

The new fit regression keeps a hat seated on a moderately tipped head through a lateral bump and at rest just past horizontal. It checks sustained inversion and a stronger shove across 20, 30, 60 and 144 fps. The 0.1.32/0.1.33 grip fails the new bump assertion. The full headwear suite passed in both 1.0 and 1.2. The truck cap continued another 0.60–0.61 m forward after first observation. The six close-range pellet tests travelled 0.409–0.536 m within the first eight flight samples. The tested DLL has SHA-256 `c5d4e6f4f42ddf5cd9d05781302fe416bd5ee46e747d911207a709de2d9a9495`. Backups are in `../MafiaModLoader/build/hat-retention-0134/`.

The owner copy in `W:/Mafia10Fixes` hot-reloaded 0.1.34 at 14:47:42.067 as generation 17 in PID 28612. The running DLL matched the tested hash. Manual retention feedback for this revision is pending.

## 2026-11-21 — Continuous mounted-to-free headwear motion (0.1.35)

The owner saw the hat appear to shoot away from the head. In 0.1.34 the physical hull started about 0.10–0.12 m above the seated visual in the reported cases. The rendered prop then closed that gap over 50 ms. The new rigid body also used an inherited velocity assembled separately from the last visible motion.

The fitted band now advances the original mounted mesh before it is removed from the wearer. It limits the rate and checks the proposed pose against other colliders. Once the displaced mesh is clear, the free hull and lined prop start at that exact world transform. The initial point velocity and spin come from the last two mounted transforms. If the wearer is returned to the native animation or the mod is unloaded mid-slide, the mounted transform is restored.

The standalone retention and slide-rate checks passed. Both full headwear suites passed. Across the recorded falls, truck hits and shots, the mounted mesh slid over 5–12 physics samples in the final runs, with a largest per-step shift of 26.5 mm. The reported transfer gaps in position, velocity and orientation were all 0.0000 at the log's precision. The truck fixture measures early forward motion before later contacts can reverse it. Both trucks carried the cap 0.95–0.97 m in four physics steps. Six eight-pellet tests travelled 0.568–0.960 m in the first eight free steps. The tests also verified floor clearance and no recurrence of the static prop self-collision. Visual feedback from the owner's original scenario is pending.

The tested DLL SHA-256 is `2383c8394fc46d12f21ad2975fe8b2238bf9732d34db148c7cf5931ef29cb37c`. Both lab copies and the files installed in `W:/Mafia10Fixes` match it. The open game in PID 28612 hot-reloaded 0.1.35 at 15:00:55.918 as generation 18, and its loaded DLL matched the tested hash. Backups and lab logs are in `../MafiaModLoader/build/hat-handover-0135/`.

## 2026-11-21 — Worn headwear follows Tommy's native fade (0.1.36)

The owner's close camera in `mise09-mesto` hid Tommy while the generated `tommycoathat` brim stayed visible. The player model change had cleared the game's object fade list. The rendered player's skin had opacity 0 and the hat remained at 1. The render callbacks now cap the opacity of the mounted player hat at the skin's actual opacity and then restore it. Released hats and the original mounted frame's on/off state are independent of the fade.

Rendered fixtures on both builds reproduced the old artifact after a player model change. At opacity 0, both fixed frames exactly matched manually hiding the worn mesh. Half opacity blended the worn hat, and returning to 1 reproduced the original opaque frame. A loose hat remained visible through every opacity step. The fixed DLL SHA-256 is `a374fcc80896ba15e7732e7e47d4ff1a7e35e044c52cbdd30917cf92ab149fb`. The owner's running game in PID 9332 hot-reloaded it as generation 2. The native D3D8 close view no longer showed the brim. The owner configuration hashes matched the pre-install values.

The full headwear suite passed in both labs with the mod enabled at mission load. The cases covered the physical fall, vehicle impact, pellet and bullet hits, foot contact and separation from different wearers. The labs were closed and their original startup flags restored. Engine findings, captures, suite output and backups are in `../MafiaModLoader/knowledge/notes/headwear-camera-20261121.md` and `../MafiaModLoader/build/hat-camera-0136/`.

## 2026-11-21 — Worn headwear belongs to the native skin (0.1.37)

In the owner's loaded `mise18-mesto`, the old TommyDelnik cap visual held opacity 0.249 while the player skin held 1.0. The per-render cap from 0.1.36 could only lower opacity, so an already faded visual could retain that value.

Mounted hat faces now share the skinned body's native opacity, culling and model lifetime. An auxiliary neck joint moves the faces during the fitted-band slide. An identity joint carries the original rigid tail at the same vertex indices and preserves the morph channels. At handover the released prop starts at the hat's existing pose and the mounted faces collapse inside the scalp with a nonsingular scale. The old render override is gone. Existing missions that still have the previous models in memory retain the prior physical handover until their models are loaded again.

Both builds passed the new render comparison at opaque, quarter opacity and invisible, repeated after native save loading and outfit selection. A world prop was still visible while Tommy was fully invisible. Both full suites passed against 114 prepared characters and 212 LODs, including the physical fall, truck impact, pellet shots and foot contact. The labs are closed with their previous startup flags.

The tested SHA-256 is `29a2dedd545f688cfddeb43394fbec38252993e4e9553b7459b516c06d10f86f`. The owner process needed a restart to clear the old model cache. The new process loaded the tested DLL, restored `headwear_before_0137_9332` and exposed the mounted cap as a joint. The owner confirmed the result. Lab captures, test output and pre-install files are in `../MafiaModLoader/build/hat-skin-0137/`.

## 2026-11-21 — Stock dog ragdolls (0.1.38)

The Motel Clark dog is a native `C_dog` (kind 0x15). Its `pes.a` skinned trunk closes over independently jointed front and hind legs, a neck and a tail. The port validates this exact hierarchy and creates 17 constrained capsules in the existing Jolt world. The last living pose and its smoothed pelvis movement seed the physics. The corpse is drawn from the current physics pose while the engine's original pose is restored after each world render. This leaves native scripts, nonlethal reactions, collision removal and save handling with the dog actor.

Both builds enter death state 0x0f when health at +0xd0 reaches zero. Verified the native hit and car-collision paths in both executables. A resolved loader bullet event supplies the direction for a bounded impulse, applied only when the dog enters physics. Near the dog the existing scenery and vehicle bodies provide collision. Actor destruction, mod unload and mission load remove the physics. Already dead dogs without a sampled living pose use their current native pose.

`tests/check_dogs.py` passes in both labs from the stock Motel Clark save. It checks that a nonlethal hit does not activate Jolt, a real game bullet and the native vehicle collision callback each produce one 17-part ragdoll, and loading a living save clears the old physics. The vehicle test calls the game's real collision response directly. Native 1.0 and 1.2 owner/lab skeleton evidence and screenshots are in `../MafiaModLoader/build/dog-ragdoll-0138/`.

Both lab DLLs and the loaded owner DLL match SHA-256 `f773461e43c952522e1bfb92c1afb8dc104da9e6dd81c410c7f5c27a03c6b9d6`. The owner copy hot-reloaded 0.1.38 as generation 2 in PID 5976. It remained in the paused Motel Clark mission with the live dog.

## 2026-11-21 — Shared articulation and dog-specific limits (0.1.39)

The early dog rig set every joint relative to the last walking pose, gave all segments the same transport velocity, and sometimes settled with the hind paws still holding the pelvis high. People and dogs now share the 4DS reference skeleton reader, the hinge and swing-twist setup, the Jolt rig stabilization, and the passive joint resistance. The human joint settings and pose mapping retain their existing behavior. The quadruped binds its own model's hierarchy and carries fixed elbow and stifle axes from the bind pose into the posed body. The remaining rotating joints have dog-specific ranges, and the tail has two physical sections.

Rounded trunk boxes and sized limb capsules give the 18 parts distinct support. Local linear and angular velocity are sampled from the native animation and clamped against pose discontinuities. A brief elbow and stifle flexion motor fades out over 0.64 s and leaves passive resistance. The impact impulse is shared by the struck part and trunk. Water drag and buoyancy use the same world path as human parts.

Both Motel Clark suites passed the nonlethal control, native bullet, direct native car-collision callback, pose check, grounding and sleep, and same-mission restore. In the reported prison mission both builds bound all four `pes03` dogs, and all eight bodies settled within the eight-second observation. The tests measured the rendered bone positions against the applied physics transforms. Captures and readings are in `../MafiaModLoader/build/dog-ragdoll-0139/`.

Human pedestrian-motion and trunk-axis offline tests passed. Both builds also passed the full native headwear suite, including human ragdoll falls, hits and the truck test through the shared articulation setup. Both labs were closed and their prior startup flags restored.

The loaded owner DLL matches tested SHA-256 `42ff7ca978043dc9993e7d6b9c7320c68685f79a0a1ecf6176b334537d7b8017`. It reloaded in the paused prison mission as generation 3 in PID 5976. The user's configuration hashes match their pre-install values.

## 2026-11-21 — Bullets meet the simulated dog (0.1.40)

The 0.1.39 native fixture ended its shot coverage after the first lethal hit. A dog that had already entered Jolt did not have a shot query. It could also retain its standing collision box several seconds after the visible death. The two C_dog volumes at +0x234 and +0x238 are removed by Death in both builds. Their owner, collision-grid membership and cleanup remain native.

Before the moving-ray call in TickShoot, the mod appends the active dogs' native volumes to that shot's exclusion list. It preserves the shooter's existing exclusions and restores the list at the ray return. Both builds' call-site bytes and collision exclusion fields were verified. The same Jolt shape query now serves humans and dogs. The shot compares dog segments, physical riders and loose hats against the native moving hit and the precomputed static impact, and finishes at the winning dog segment through the native end-of-range path. A bounded impulse goes to that segment and the trunk. The diagnostics report the count and most recently struck segment.

Both Motel Clark fixtures now fire into a sleeping dog after the original lethal shot. Both dog boxes still showed up in ordinary moving-world queries. A control shot made one native ground impact. The dog intercepted the next shot exactly once, woke and moved, and the ground impact count stayed at one. Both fixtures also passed the nonlethal control, vehicle collision callback, settling and restoration of a living save. Evidence and the pre-install files are in `../MafiaModLoader/build/dog-impacts-0140/`.

Nonlethal hits still use the game's dog reactions. The mod has no quadruped knockdown and get-up transition. Dog ragdolls do not yet receive the mod's explosion impulse, do not have a blood or impact effect for a shot resolved on the corpse, and do not serialize the individual simulated transforms. The validated rigs are `pes` and `pes03`. The direct native car callback exercised the death path. Controlled wheel contact, buoyancy and a shotgun burst against a dog corpse still need native scenarios.

Both full native headwear suites passed, including shots intercepted by loose hats and eight-pellet shots at wearers. The tested DLL SHA-256 is `280b366a6162123ed9028145fa104a125bbb1d52fb84cbda8c5d8b5b986f415f`. The owner copy loaded the same DLL as generation 2 in PID 11492 and remained paused in `mise17-vezeni`. The labs were closed and their original startup flags were restored.

## 2026-11-22 — Dog impacts, save poses and railway motion (0.1.41)

Strong nonlethal hits retain the game's damage and enter physics. The engine's dog locomotion is held while the body settles. On dry support the body blends into the native stand clip. A living physical dog still takes native damage at the resolved segment. The death handoff follows health so a stale AI action cannot bring a dead body back to animation.

Physical dogs use the shared radial blast profile and the native blood effect at the shot contact, respecting the mission gore setting. The save companion carries the birth pose, all 18 part transforms and velocities, and sleep status. Actor matching uses model file, frame name and saved engine position. Native saves without the companion use the game pose. The fixture displaced a body with a real explosion, saved, and restored it asleep at its saved centre.

Both builds exercised nonlethal recovery, explosion reach, native blood and save restoration. A real car in the city struck a native dog and its driven tyres touched the physical body. Both stock model files, `pes02.4ds` and `pes03.4ds`, floated in the Little Italy river on both builds. The submerged trunk supports the lighter limbs.

Railway riders start with native speed along their carriage axis. Their temporary bone pose is restored before native simulation, and street scenery no longer delays physics inside the carriage. In both builds the native tram and train accelerated and braked with a ragdoll held in the cabin. A/B with the same death and without the mod gave final speeds within 0.06 m/s in the tested cases.

The owner received 0.1.41 (SHA-256 `60620d19e899d5fc202bf979941c2a6245c7fd29eb685182836d85743800786e`) by hot reload while paused in prison. Regression evidence is in `../MafiaModLoader/build/ragdoll-completion-0141/`.

## 2026-11-22 — Stronger dog bullet reactions (0.1.42)

Dog bullet impulses are multiplied by six when a fatal hit starts physics and when the bullet hits an existing rig. Most of the force moves the whole body. A shorter contact lever and a local velocity limit protect the struck joint. The accumulated budget of 36 N s per physics step limits point-blank pellets without dropping their hits or blood effects. Light nonlethal reactions, blasts and car contacts keep their own response.

The native dog suite passed on 1.0 and 1.2. Both labs measured 34.8 N s at the lethal handoff, 31.8 N s on an already resting body, and eight resolved shotgun pellets stopped at the 36 N s budget. The repeated train and tram motion suite passed. In the 1.0 tram repeat the native route controller chose different braking states between the two runs (9 versus 7 and 0), with an observed final difference of 0.56 m/s. Evidence is in `../MafiaModLoader/build/ragdoll-dog-shots-0142/`.

The owner's copy has 0.1.42 installed for the next launch. SHA-256 of the tested and installed DLL is `82fab7b29c3383ff897adba0f2348af85d6d9059fcf375ce3d4c061aaa774ee5`. Both labs were closed and their original startup flags restored.

## 2026-11-22 — Dog muzzle contact and neck limits (0.1.43)

The old head capsule used the distance between the head joint and the jaw hinge. A fitted comparison in Motel Clark found up to 16.4 cm of head geometry outside that capsule. The head now uses a rounded convex hull fitted to the stock skin's head and jaw vertices in the captured pose. Padding accounts for Jolt's contact slop. The hull handles both contact and repeat-shot queries. The dog's head has a local angular-speed cap and enhanced Jolt mesh-edge contact handling for fast impacts.

The neck and skull cones use their own rest poses and favour flexion down. Their upward limits in the sagittal plane are 18 and 14 degrees, with downward limits of 34 and 26 degrees. The 18 saved parts retain their order. A sleeping version 2 pose checks for an intersecting floor at the old muzzle and settles once with the fitted collider. Version 3 saves restore sleep directly.

Motel Clark passed on both builds, including heavy nonlethal recovery, lethal and repeat shots, blasts, a point-blank pellet volley, a vehicle impact and a save round trip. The final prison run settled four dogs per build with the lowest sampled head vertices 1.5 to 2.1 cm above the native ground. Both builds intercepted a low shot in the head collider. The 1.2 shot reached about 31 degrees of upward pitch. The other stock skin, `pes02`, fitted the same 88 head and jaw vertices and passed the water test in both labs. A saved 0.1.42 pose in 1.0 resettled above the ground. The standalone world-step, trunk-axis and pedestrian fixtures passed.

The tested DLL was hot-reloaded into the owner's paused prison in PID 8232. The active file matches SHA-256 `6e302aa3d7835d3ee26dacf0cf04fad31d9bfbcc80255f816f99d202f445c58c`. Both laboratories were closed and their previous startup flags restored. Measurements, screenshots and installation backups are in `../MafiaModLoader/build/dog-head-0143/`.

## 2026-11-22 — Railway station barriers and duplicate carriage collision (0.1.44)

The owner's paused `metro5` showed a body against the rear panel of the first trailing carriage. The frame was too late to recover the impact by itself. Native collision queries found material-33 upright slabs across that station's rails at world Z −26.759 and −72.529. Both labs reproduced the impact on the normal route. At the entrance the train was already at 12.5 m/s, and the rear-panel contact approached at 15.42 m/s in 1.0 and 15.93 m/s in 1.2. A native slab (flags `0x21000083`) also held the body on departure, producing up to 8.87 m/s at the rear panel. The replay separately found the carriage body and bench in the stationary visual cache while the carriage supplied its own moving collision.

Jolt ignores upright material-33 native slabs for rail occupants attached to their cabin. Platform walls remain in the native collision grid, and exterior ragdolls still see the static world. The scenery importer excludes the visual subtree of each carriage with a simulated occupant before building the static set. Carriage movement and the native route controller keep their normal input.

The bounded `ragdoll.railtrace` command returns recent steps for the active mission, optionally filtered by model address. Each sample includes native speed and target, cabin velocity, relative body pose and motion, axial cabin contacts, the strongest outside contact source, and rejected barrier contacts.

`tests/check_rail_station.py` confirmed the duplicate stayed out of the static world, the two native barrier rays still hit, and the ragdoll remained aboard through the entrance and exit on both builds. The largest axial contact over those four passages was 0.086 m/s. The standalone world-step fixture also passed. The verified DLL was hot-reloaded into the owner's paused freeride with Tommy still aboard. SHA-256 `bb8e5955fc74102b6c2633bfdd23afae8939a8af3728005864d8f4f29d65d01f`. Test logs, the owner capture and backups are in `../MafiaModLoader/build/rail-passenger-transition/`.

## 2026-11-22 — Solid elevated-train end panels (0.1.45)

The owner's next capture showed a body partly through the moving end wall. Its pelvis was at carriage Z −5.258 m against a wall contact at −5.158 m. The retained samples showed no outside contact and very little relative motion. They show the stuck state, while the initial crossing preceded the retained interval.

The trailing `metro` carriage now cooks transverse faces at both ends of its fixed shell as convex panels backed away from the interior. The panels follow the original faces, including their cutouts. Door and window visuals, the cabin floor, and benches retain their existing mesh collision. The solid interior face can return a body inward after it crosses the thin rendered surface. In the standalone A/B test, the old two-sided surface settled the overlapping part 10.0 cm outside the panel. The solid panel returned it 12.5 cm inside. Both variants let the control part cross the neighbouring opening.

On both game builds, `metro5` used 146 solid panel sub-shapes and passed the station entry and exit tests. The final DLL hash is `c8f0cbcac0b16e38b5efdbb8dc0d458d599fc921285651fae9794735c1725b64`. The capture, backup and checks are in `../MafiaModLoader/build/rail-panel-0145/`.

## 2026-11-22 — Shared collision for native pedestrian barriers (0.1.46)

People, dog rigs and detached hats share one Jolt world. Their shapes, joints and game handoffs differ. The station hotfix had coupled barrier rejection to rail occupant contacts, so the same plane could still stop a dog, a loose hat or a pedestrian ragdoll.

The common scenery importer now skips upright native material-33 slabs before any Jolt bodies are built. The engine keeps its native barriers for walking gameplay and native rays. Native floors, ordinary slabs, the visible wall meshes and the carriage's solid panels keep supplying physical contacts. The contact listener has no body-specific barrier exception.

The standalone world fixture imported an invisible barrier, an ordinary solid wall and a floor with the barrier's material. The thin rigid body and both articulated-body shape and layer cases crossed the barrier and stopped at the solid wall. The floor remained present. The native tests and binary backups are in `../MafiaModLoader/build/shared-barriers-0146/`.

The full dog and headwear suites passed in each build. Both `metro5` station runs retained native ray hits against the barriers and kept the ragdoll aboard through the entry and exit. The first 1.0 attempt timed out before the native passenger roster populated. The retry passed. The DLL with SHA-256 `5b5e514c70010620b93bfddba0028243be603f33c483e2fcdea86d5fee508c3c` is active in the owner's game. Both labs were closed and their previous startup flags restored.

## 2026-11-22 — Live occupants in an exploded car

Both labs reproduced visible roof penetration on 0.1.46 when the native explosion killed two initially live occupants of a Bolt-Thrower. With the mod unloaded, the charred driver and passenger stayed in their native death poses inside the wreck in the same view. The engine keeps the actor and model root, replaces the skeleton with the charred model and parents the root to the wreck after the generic explosion callback. The next tick adopts both bodies using the last pose snapshot. That snapshot supplies stale bone handles along with the pose values, and both labs reported a refused write to an invalid LS3D frame.

The first-frame handoff needs the charred skeleton's current bindings and a validated pose in the wreck's space. This investigation changed documentation only. See [the engine notes](../../MafiaModLoader/knowledge/notes/car-explosion-live-occupants-20261122.md) and `../MafiaModLoader/build/car-explosion-live-occupants-20261122/` for the A/B captures and sampled state.

## 2026-11-22 — Charred occupants retain their physical pose (0.1.47)

Human ragdolls now resolve their live skeleton before creation. A change of bone frames or root parent invalidates both the prior pose and its velocity history, even when the model root address survives. Live occupants move from the native charred death pose into the wreck's physics. Existing ragdolls in native seats keep their body serial, pose and accumulated blast velocity. On the car explosion completion event the port binds their new bones and transfers the existing parts and seat anchor into the replacement wreck's space.

The wreck cabin backs the visible roof and wall panels with solid collision on their outward side. Coverage comes from the stock wreck triangles viewed from the seating area. The side-wall fixture moved an overlapping part from 10.0 cm outside the thin surface to 12.5 cm inside the solid panel. The neighbouring opening remained passable.

Both builds passed all three front-seat scenarios. A Bolt-Thrower started with two live occupants and then with one already dead driver. A Masseur Taxi started with an already dead passenger. The fixture checks the charred skeleton, the new parent, continuity of the existing body serial, physical head position, rendered bone error and the presence of solid cabin panels. The tested DLL hash is `ddf65306d9a137f5cdd4abe95e2943ad785a9abfeb6bdd7f7c1f0a2a5fab8661`. Evidence and backups are in `../MafiaModLoader/build/car-explosion-handover-0147/`.

The loader's blast recovery and carjack regression passed 26 checks per build. The verified mod is installed in the closed Mafia10Fixes copy and will load when the owner next starts it.

The final taxi captures retain a small sill-edge artifact. The side-wall fixture measures an overlapping physical shape, so it does not cover visible skin at that seam. Loose corpses without a native seat are outside this handover.

## 2026-11-22 — A traffic driver's body survives its car explosion (0.1.48)

The owner's city freeride lost an existing traffic driver rig in a car explosion. Traffic drivers are models in the native roster. The engine's charred C_human conversion does not run for them, and the old roster releases their models. Both labs reproduced the disappearance before the fix.

The completion event transfers the existing body and seat to the newly registered wreck and replaces the traffic model with the native charred asset through the prop service. The replacement writes bone positions as well as rotations to match the physical pose despite different bind offsets. The same body remains active outside a roster. The source car's own seated bodies react to the wreck's movement and collisions. Nearby bodies can still receive the blast.

Both labs preserved the same body serial, seat and visible charred model. The drawn neck matched the physical joint. SHA-256 `46b6486d4ede97f51e4d621ca45d6d6722c87c00fae932358df448b21365aa47` is active in the owner's paused process 16620. Captures, logs and backups are in `../MafiaModLoader/build/traffic-explosion-0148/`.

The Bolt-Thrower and Masseur Taxi native-seat cases passed on both builds. The charred traffic props were removed on mod unload in both labs. The standalone pedestrian-motion check passed.

## 2026-11-22 — The frozen silhouette comes from the explosion decal

The follow-up capture retained the same charred driver. The translucent figure was a separate native blast scorch with the character's animated geometry baked into it. MafiaModLoader fixes the shared projector at creation and keeps the scorch on nearby scenery. The repaired owner capture shows the street stain and visible driver. Both labs preserved the 0.1.48 driver rig with the fixed host. See [the projector investigation](../../MafiaModLoader/knowledge/notes/car-explosion-live-occupants-20261122.md#frozen-silhouette-in-the-blast-scorch).

## 2026-11-22 — Native shadow reception on loose hats (0.1.49)

The common detach path uses Mafia's dropped-item receiver policy on the new prop. Native shadow projection skips every visual in the released hat. Lighting and texture projection remain active. The wearer keeps the native mounted skin, while the car still casts its ground shadow.

The headwear suite checks the receiver and texture-projector flags after normal releases of five models. Both builds passed the full suite and the mounted-cap fade and mission reload fixture. The separate Phantom comparison verified the retained ground shadow. Mafia10Fixes loaded the tested DLL in its running process as generation 2. See [the investigation](../../MafiaModLoader/knowledge/notes/headwear-dark-20261121.md).

## 2026-11-22 — Softer car contacts with loose bodies (0.1.50)

The shared car contact solver uses one-quarter of the car proxy's inverse mass and 15% of its inverse inertia against loose dynamic bodies. It caps friction at 0.45 for those contacts. A body keeps its own solver mass, and the car still gets a finite reaction and wheel support. Body-to-road contacts and cabin contacts keep their existing material and response.

The generic grounded-segment fixture at 8 m/s reduced the peak upward kick from 0.416 to 0.111 m/s and the peak turn from 1.107 to 0.179 rad/s. The body's displacement went from 0.569 to 0.589 m. The native car-impact suite passed eight checks per build, including an ordinary truck contact at 6 m/s. The owner's high-speed Thunderbird drive was left for their manual check. The verified DLL is active in Mafia10Fixes as generation 3, with the owner's mod settings preserved.

## 2026-11-22 — Physical seat occupancy in convertibles (0.1.51)

The pelvis constraint yields to an upward launch or a body crossing its range. The physical cabin still collides with the limbs. When the complete body clears the cabin bounds, the engine releases the native seat and links the actor back to a world sector. The existing Jolt body retains its pose and velocity.

An incoming free body can meet the detailed cabin through a roof opening. The opening and cushion come from the current car mesh near a native empty seat. A slow body sustained on the cushion for 0.15 s becomes the native seat owner with its current pose and without a pelvis constraint. The standard explosion uses that seat to rebind the body to the charred model and wreck cabin. The standard Action uses the same seat to start a physical pull.

The Lassiter V16 Roadster fixture covers the two seat transitions followed by an explosion or carjack in each build. Existing explosion cases for the Bolt-Thrower and Masseur Taxi passed in both builds. The fixture uses controlled Jolt impulses to isolate the consequences of an exit and a landing. A body landing in the footwell has no native seat. Roster-only traffic occupants and pedestrian models still follow their existing ownership paths.

The tested DLL, SHA-256 `491597130AD6B83764D5C6B334DA47340E373BE6879B361501E99A1C0D29AF92`, is installed in the closed Mafia10Fixes copy for the next launch.

## 2026-11-22 — Clear the doorway before entering a car (0.1.52)

When Tommy requests an empty seat, the port projects nearby free corpses' torso capsules into that seat's doorway and checks the route above the footwell. The native pull briefly receives the blocking actor as its target. It clears the native seat as it starts the existing victim track. The same Jolt body follows Tommy's existing physical grip and falls to the street.

The port resumes native entry after that grip releases, the pull track finishes and the doorway is clear. It checks that the car and seat are still available. The pending request is discarded on actor destruction, car explosion or world reset. Bodies lying clear of the entry route allow ordinary entry immediately.

Both labs passed the police Tudor scenario with a free body in the driver doorway and the comparison with a body beside the car. The test checks one Action, the pull animation, a physical grip, the original body serial and native driver-seat ownership after the pull.

The convertible regressions also passed in each build. The verified DLL is active in Mafia10Fixes as generation 2. The existing pause and the officer's drawn pose were preserved during installation.

## 2026-11-22 — Separate human and canine bullet impulse (0.1.53)

The human settings return to their values before `82f79d1`: 1 N s per damage point, 120 N s per shot and 8 m/s of local velocity. Saved user overrides still apply. A dog entering physics on a lethal shot and an existing dog rig now use the same 0.477 N s per damage point and a 54 N s per-step budget independent of the human settings. The local joint allowance stays at 4 m/s. The extra impulse mainly moves the entire rig.

Both builds measured 54 N s at the dog handoff, 47.7 N s after a 100-damage repeat shot and a capped 54 N s on the close-range pellet volley. The full Motel Clark fixtures passed, including living recovery, native effects, blast, car impact and save restore. The city human sample measured median early pelvis movement of 0.569 m/s in 1.0 and 0.585 m/s in 1.2 after repeat shots, down from 1.575 and 1.717 m/s. The same build is active in the owner's paused prison as generation 3. See `../MafiaModLoader/build/shot-balance-0153/`.

## 2026-11-22 — Human animation-to-physics handover (0.1.54)

The existing hit filter captures the skeleton before the game's hit reaction. The displayed geometry seeds the pose. The animation tracker checks the playing clip, state, native clock and skeletal binding for compatible motion samples. A nonlethal hit closes the sample interval across the reaction. Only native actor root motion, the native falling speed and the carrier's point velocity supply bulk movement. Local limb motion from an accepted interval has zero net linear momentum and is sampled independently of the displayed pose.

The stationary door replay covered the native Wright Coupe Gangster exit changing directly into a hit reaction, followed by a fatal hit in both builds. The inherited pelvis speed was 1.67 m/s. The running fixture kept roughly 5.0 m/s, the controlled airborne seed kept 4.16 m/s down and the moving car supplied 7 m/s. The standalone motion fixture injects a displaced start pose and verifies that its displacement contributes no velocity. See `../MafiaModLoader/build/animation-handover-0154/`.

The convertible seat and occupied-car explosion regressions passed in both labs. Mafia10Fixes loaded the verified DLL in its paused Freeride as generation 4.

## 2026-11-22 — Native movement channels and cross-seat pulls (0.1.55)

Consecutive hits during native passenger exit exposed an animated displacement in the actor position, including 5.75 m/s of false upward bulk speed. A human now takes bulk velocity from the native movement vector and fall speed in the states that run movement, or from the car or rail carrier. The hit filter samples these before the damage reaction. Compatible skeleton samples still supply relative limb velocities with zero net linear momentum.

A dead body can block a doorway even while the other seat owns it. The game receives that same actor as the selected door's pull target. After the physical grip releases, continuation checks the requested doorway, native seat availability and the existence of the original actor and car. The hand solver uses actual palm reach and turns each wrist to the grasp point. The trace records palm and wrist positions separately.

The Wright Coupe Gangster replay passed through both doors on 1.0 and 1.2, with the victim's original bone pose and either an empty native roster or ownership by the opposite seat. A single Action continued to entry after the same body crossed the doorway. Three of eight traces exceeded the existing grasp-point speed threshold around cabin contacts. A synthetic closed door through the far foot can still hold the leg and prevent entry. The consecutive-hit car-exit, fall, running, moving-car, convertible and explosion checks passed in both labs. The verified DLL is active in Mafia10Fixes as generation 7. See `../MafiaModLoader/build/root-motion-0155/`.

## 2026-11-22 — Live reports of occupied seat entry (open)

The owner reported entry into a passenger seat blocked by a body and a separate entry into a Falconer Gangster with a body in the driver seat. On 0.1.55, a live Wright Coupe Gangster passenger pull found the body and brought both palms to the chest, but the reach window closed before the physical grip latched. A separate completed native extraction left the victim's clip ID at 312 after the clock reached the end. `BeingPulledFromCar` checks that ID alone, and `BodyInEntry` can consequently omit a body which still occupies the entry path. The final entry branch from the reports and the native vehicle event corresponding to the Falconer case are still unresolved.

Evidence is in `../MafiaModLoader/build/seat-entry-followup-0155/`; the loader journal records the distinct vehicle events and remaining pull jerk and trapped-foot cases. The owner requested diagnosis and documentation only. The installed version and source code are untouched in this follow-up.

The owner resumed development and supplied the paused Falconer case. Tommy already owned seat 0 at 1554 ms of the native driver's entry animation. The 0.1.55 obstruction query selected body 11934 in that frame. The victim had no active or stale extraction animation. The evidence captures native reservation before the completed vehicle entry event, with a physical body still crossing the sill. See `falconer-paused.json` in the evidence folder.

Candidate 0.1.56 separates physical doorway obstruction from eligibility for seat transfer and checks every body capsule. A blocked pull cannot fall through to normal entry. Completed victim tracks no longer act as active pulls, and stable palm contact can establish the grip at the first outward frame. These changes target verified holes in the earlier logic. The action-time cause of the Falconer reservation still needs a matching replay.

Native in-cabin side changes also check the physical path to the destination. Both builds verified the stock automatic slide towards the driver's seat after a passenger-door Action. With the captured Falconer body occupying the driver side and an empty native slot 0, Tommy kept his passenger seat.

Door meshes now refresh when the current hinge transforms differ from the cached physics sample. The Falconer door travelled about 0.56 m and the largest sampled discrepancy between its visual and physical bounds centres was 0.021 m. At the initial native-to-physics handover, bodies born inside a hull reuse the existing articulated leg fit to resolve overlapping footwell surfaces. On the Falconer replay this reduced a measured 0.027 m penetration to zero before the first physics step.

The normal-speed Wright passenger replay attaches both hands and pulls the trunk outside. A lower limb can stay caught on the cabin after release, leaving both seats free of native owners and entry blocked by the remaining body. Full extraction and body contact against a closing door still need coverage. The user's paused session keeps the installed 0.1.55.

## 2026-11-22 — Passenger entry menu follows physical driver occupancy (0.1.57)

At the front passenger door, the native drive choice is available while the driver seat is clear. A dead native driver or a physical corpse in the driver path suppresses that choice before the game creates its Action list. The passenger choice and unrelated interactions keep their native order. The native menu takes the passenger action directly when it is the only entry.

## 2026-11-22 — Extract before using an obstructed passenger seat (0.1.58)

The obstruction query covers the upper body over the seat cushion through to the cabin centre. When a corpse still blocks the requested entry and the native hands start to retreat, the existing grip continues outwards within the current arm reach. The same contacts and collision constraints drive this stage. Native entry resumes after the door clears, keeping the player's original choice of a passenger seat or the native slide towards the wheel.

## 2026-11-23 — Recheck the native entry while the seat is reserved (0.1.59)

The obstruction query runs on the resolved car at the native entry branch. A body that enters the path while Tommy is climbing in invalidates the reservation before the native finish. The engine's on-foot finalizer restores Tommy's interaction state, and the original action resumes from his approach point. The Falconer replay verifies both a body present at Action and a body arriving during the entry animation on 1.0 and 1.2.

## 2026-11-24 — Player archive validation (0.1.59)

Both labs passed 16 extraction assertions each after installing the combined archive into an empty mod layout and again after upgrading only the ragdoll in the public v0.1.10 bundle. The older host also passed the Falconer late-arrival replay in both builds. The four standalone fixtures passed. The two archives contain the same ragdoll DLL used for the seat regressions. The [release notes](RELEASE-0.1.59.md) identify the tested upgrade and the SDK patch for source builds.

## 2026-11-25 — Prioritized ragdoll orbit camera (0.1.60)

The orbit registers a priority 0 camera provider and scopes Aim X, Aim Y and the two camera-cycle
actions to that provider. Higher-priority cameras keep their view while the body is simulated.
The orbit's recovery blend follows a wall-clock deadline even when its callback is preempted.
Hosts with the older ABI use the existing legacy camera and action capture.

Both builds passed the two-provider replay, including mouse capture after resumption, expiration
while preempted and cleanup on a same-mission load. Both exercised the same 0.1.60 DLL with the
public host from the v0.1.10 bundle and passed the legacy-camera path. Both lab hosts were
restored to the current build after the comparison.

DLL SHA-256 `C1E855F9F0D9A0141D3407B97D9EE10C0CCFFE7448F1C2E09A656DA00E7D1EDE`
is installed in Mafia10Fixes. The previous files are in
`mml/backup-ragcam-provider-40fed64fa80a4e10952900121a17805d/`. The owner copy was closed.

## 2026-11-25 — Shared player car interaction SDK (0.1.61)

The loader supplies the native car choice, initial entry, front seat switch and completion phases.
Its SDK starts extraction, checks and cancels entry reservations, and resumes native entry. The
ragdoll's obstruction tests, target choice and constraints remain mod policy. This DLL requires the
car interaction SDK and reports the missing service when loaded on an earlier host.

Both labs verified the native dead-driver extraction, hiding the occupied driver choice from the
passenger door, cancellation when a body arrives during entry, and coexistence with a second filter.
In a separate Falconer passenger extraction replay, the body could settle back into the cabin after
release. Tommy stayed outside. The old host and ragdoll 0.1.60 reproduced this on both labs.

DLL SHA-256 `56B4C68C55AEC41BFC1A3A9F42FD15926A893207C33769BF7D05C52218EE9C6A`
is installed in Mafia10Fixes with the matching host and verified on disk. The previous files are in
`mml/backup-car-interaction-sdk-4fea421dedfa4806b9af34b7dba7f01b/`. Windows refused automated
startup of that copy with error 740.

## 2026-11-25 — Transport occupant events (0.1.62)

The loader supplies the road and railway occupant models before the native death pose, and the
original and cloned traffic driver models during native extraction. The mod revalidates
the observed carrier, model and occupant identity through the SDK. Its simulation keeps the
same physical body when a traffic driver is promoted to a human actor.

Both labs passed the four-occupant model event checks and the driver-clone handover. The first
rail shot replay on 1.2 registered one hit from below the tram floor. The complete repeat passed
both builds. The shot trace still uses the existing mod hooks.

DLL SHA-256 `99DA1217682AB69D113C18A42D87D170661F80B85D7F9BEC3C8BF8A179840109` is installed with
the matching host in Mafia10Fixes and both labs. Owner backup
`mml/backup-transport-sdk-2109524782644e23a72d4d074500710e/`. Windows error 740 blocked the
automated launch of the owner's copy.

## 2026-11-25 — Railway operations moved to the SDK (0.1.63 candidate)

The native carriage query, deck ray, and human attachment and exit now use the shared host.
The Rust railway fixture passed on both builds with the candidate loader. End-to-end recovery
still fails when the player is displaced at ragdoll start. The same failure reproduces with
the 0.1.62 pair. Testing a fresh tram boarded through the SDK reproduced the displacement
with no direct fixture writes when boarding. The host now propagates the model's final parent
to the descendant pose caches after the native link changes. Both builds passed all 32 railway
and Rust SDK checks. The verified pair is installed in Mafia10Fixes with a backup in
`mml/backup-railway-sdk-a0d3e9cf9ccc44d5ad18706470df2cdb/`.

## 2026-11-25 — Transport shot events (0.1.64)

The loader owns the road and rail Hit hooks and passes the matched model and shot identity.
The mod still calculates the physical impulse. Both labs passed the occupant and shot replay.
The tested pair is installed in Mafia10Fixes with the previous files in
`mml/backup-transport-shot-49f06f99de384173a9004d87c0c9d8d5/`.

## 2026-11-25 — Moving projectile SDK (0.1.65)

The mod supplies capsule and rigid-body candidates through the loader. Native collision bounds,
nearest-hit arbitration, projectile termination and scoped dog-volume exclusions are SDK
operations. The transport and Motel Clark replays passed on 1.0 and 1.2. The tested pair is
installed in Mafia10Fixes, with backup `mml/backup-projectile-sdk-bfbe731b183f4fe992d2d9f0f6caaa77/`.

## 2026-11-25 — Dog lifecycle SDK (0.1.66)

The mod uses shared native hit outcomes, AI filtering, collision handles, placement and
locomotion reset. Both labs passed the Motel Clark replay including nonlethal recovery,
repeat projectile hits, car impact and restoration from the game's save. Mafia10Fixes
has the verified pair, with backup `mml/backup-dog-sdk-34dc4851db4542fd86441b240dbd5fbd/`.

## 2026-11-25 — Shared frame services (0.1.67)

Railway passengers, dogs, headwear and physical body posing use the shared frame SDK.
Both labs passed the railway recovery and per-view visibility tests.

## 2026-11-25 — Pedestrian motion SDK (0.1.68)

The loader supplies the scoped dodge and vehicle collision corrections and paired car
impact observations. The mod still chooses which pedestrians to correct and captures
their physical handover. The railway shot path also checks the native carriage floor
when the visual shell leaves a seam. Both labs passed the dodge, pose handover and
transport shot replays. The installed pair and prior files were verified in Mafia10Fixes.

## 2026-11-25 — Road seat SDK (0.1.69)

The mod reads the host's native seat snapshot and delegates dead-occupant attachment,
relocation and exit. The live driver extraction and passenger menu checks passed on
both builds. The verified pair is installed in Mafia10Fixes.

## 2026-11-25 — Frame tree and pose batches (0.1.70)

Live frame metadata, lookups, hierarchy and transforms in the posing, headwear,
scenery and vehicle code now use the shared SDK. Both labs passed 86 checks across
the frame, joint, railway and car extraction fixtures.

## 2026-11-25 — Public native motion SDK (0.1.71)

The mod uses the loader's public ABI for its remaining game state, position, movement,
wheel and prop operations. Both labs passed 90 integration checks plus the separate
pedestrian, Motel Clark, transport shot and railway acceleration and braking
replays. The verified binaries are installed in Mafia10Fixes. The full headwear
replay passed in both labs, including the civil12 street shot that left the hat
attached on the 0.1.69 baseline. The moving civil15 fixture measures its original
forward travel requirement before the first ground contact.

## 2026-12-06 — SDK controller grips

Register the loader's optional `ragdoll_grip_provider` for controller clients. The ray test uses
the physical Jolt segments and stops at native scenery or moving obstacles. Each free body can
accept two hand constraints from one owner. The provider reports a held surface and nearby
external contact, bounds the anchor's travel and applies a bounded requested release velocity.
Each grip expires when tracking stops. Actor and world lifetimes invalidate its handle.

The paired host and ragdoll passed 17 checks in each loader lab through the SDK test client.
Both eye textures were received during physics motion. Client reload and intentional client fault
returned the body to physics and a fresh client could acquire it again.
Native Direct3D 8 in 1.0 passed another 17 checks including renderer selection. The verified
loader and ragdoll binaries are installed in Mafia10Fixes. Its bridge launch requires elevation.

## 2026-12-06 — Native dropped weapons in Jolt

The mod uses MafiaModLoader's dropped-item service. It inherits the native throw and creates a
rounded box from the model's bounds in the same Jolt world as the ragdolls. The native model,
pickup registration and ammunition are carried through the physics handoff. Held items follow
the SDK controller kinematically and resume dynamic physics on release.

The isolated runtime passed 17 checks per build with dxwrapper and 17 more in 1.0 with native
Direct3D 8. The fixture recorded a contact with a simulated ragdoll, verified ordinary Action
pickup and checked grab, release, client reload, save restoration and exact ammunition through
the SDK client. The mod retains its previous behavior on a loader without the dropped-item service.

## 2026-12-06 — Rigid and skeletal model surfaces

Rigid props, drops and hats share the triangle-prism contact cook, the triangle ray query and
the configured reaction to bullets, blasts and animated contact. A render offset can be applied
to the ray surface while its impulse is delivered at the corresponding point on the solver body.
Humans use skin-weighted surfaces that follow the simulated parts. Convex contact hulls are
distinct from the triangle surfaces used for projectile hits. Anatomy still supplies inertia
and the fallback shapes when model geometry is unavailable. The headwear attachment's triangles
are excluded from the wearer's skeletal surface and the released hat registers its own surface.

`ragdoll_world_step` now links the model cook and checks contact and projectile clearance through
a model opening. It also checks the linear and angular reactions to a projectile on a face.
Native transport, mission physical actors and quadrupeds still have their existing physics paths.

The candidate passed 23 live drop and prop checks in each build. Five headwear models detached
in the basic fall cases. Direct shooting, walking contact and the truck test also passed. The
shotgun carry fixture still failed on Civil17 in both builds. The candidate was kept in the labs.
See `../MafiaModLoader/build/model-physics-20261206/` for the live receipts and baseline comparison.

## 2026-12-06 — Mission props, transport, quadrupeds and release clearance

Use the extended provider for script-owned native physical objects. The host preserves actor
identity, transfers native impulses and keeps linear and angular velocity current for saves and
backend handoff. Native props, SDK props, drops and hats use the rigid triangle cooker. Road
vehicle proxies use the same surface cook with native wheel contact, and rail proxies use its
two-sided mesh mode. Canine parts share the human skeletal cook with their own bone binding and
inertia. Pending nonlethal hits maintain their ground request until the handoff is possible.

The hat band allows progressive lateral opening. A shared mesh-footprint query keeps the
handoff above native terrain and omits the positional correction from the released velocity.
The fixture now uses the simulation time and the measured launch velocity, and selects a real
pedestrian route for the moving wearer. The 1.2 suite completed and the final two 1.0 shooting
cases passed on a focused repeat. Each build passed the 27 weapon and prop checks. The paired
host and mod were installed and matched their live SHA-256 values in Mafia10Fixes PID 14780.

The canine skin now supplies a posed head contact hull with solver-slop padding through
the common skeletal cook. The final DLL passed both Clark's Motel replays, including settling
after a shot and after a vehicle collision. The unchanged transport path passed both driver and
passenger fixtures, including shots blocked by the carriage floor. The final weapon and native
prop suite passed 28 checks per build. The final installed ragdoll hash starts `1E8D109B` and
was verified in the owner's PID 2356 on system Direct3D 8.

## 2026-12-06 — Corpse and grounded weapon regression fix

Keep the skin synchronized when a sleeping body's native model root or pelvis translation
changes. With an SDK that exposes `human_corpse_collision`, ragdolls with a cooked model
surface suppress the duplicate moving sphere on dead humans outside vehicles. The mod
releases that suppression with its body. The player can walk across a corpse and the
ragdoll still receives contact from walking and from loose items.

Use the common model footprint to resolve shallow native floor intersections before
publishing settled weapon poses. Keep the tangential motion and spin. The dropped-item
preset supplies rebound and slide in the shared supported-hit response. The two game
fixtures verified a normal throw, clearance at the lowest mesh vertex, travel of more than
55 mm after one downward shot, and synchronization of the visible pelvis on wake.
Both builds passed all 36 checks. The offline Jolt world fixture also passed. The checked
mod (`9656A58B…`) was installed in Mafia10Fixes alongside the compatible SDK host.

Both labs also corrected a 28 cm native translation applied to the sleeping officer and
restored the original moving proxy on mod unload.

## 2026-12-06 — Dropped weapon settling

The continuous native floor correction was moving active drops between solver steps and
keeping them in motion. Let Jolt solve active contacts. Check the native model footprint
once on entry to sleep, and correct shallow penetration without waking the body. The
published model and projectile surface use the same corrected pose.

Both labs passed the 41-check fixture, including stable poses before and after a shot.
The offline Jolt fixture passed. The checked DLL (`9D7A1D6B…`) hot-reloaded in
Mafia10Fixes, where three drops kept identical poses for 90 samples each.

## 2026-12-06 — Road impact and rigid contact audit

Audit baseline is `8f4cb3a` and the five December 6 changes through `219c45c`.

| Change | Audit |
|---|---|
| `aeb8dd4` controller grips | Keep the SDK provider and owner-scoped constraints. This path creates no hands during ordinary vehicle impact. |
| `333d894` dropped pickup lifecycle | Keep native pickup identity, ammo and controller release. Record pose and velocities together before native settling changes the pickup record. |
| `72ab10d` shared model contact | Keep the shared model geometry, exact projectile triangle queries, and skeletal contact with anatomical inertia. Restore cached convex road-car parts in place of per-triangle prisms and exclude passive dogs outside the original focus radius. Pending dog impacts keep their own focus. Use closed convex pieces for hard props and leave soft hats on the shell policy. |
| `3b0a7e8` corpse and grounded weapon | Keep the rotation and translation checks and scoped native ghost-collider release. Remove forced weapon rebound and continuous terrain position correction. |
| `219c45c` settling-only lift | Remove the floor lift at the sleep transition. The final model pose comes directly from the solver. |

Both floor queries agreed even when a test weapon's lowest point was over 35 cm below
the road. This distinguished the contact failure from a discrepancy in scene height.
The solver uses a 1 mm penetration allowance and separate rigid component contacts.
Enhanced mesh-edge handling and additional position iterations are enabled for solid
rigid profiles. The projectile applies one bounded impulse at the hit point.
The contact pieces approximate concavities at physics resolution. The projectile
surface remains the original visual triangles.

The standard drop and prop suite passed all 42 live checks in each build, including
the lowest visible vertex after the first and second landings, forward motion after
the oblique shot and a stable sleep after both landings. The Jolt world fixture passed
its contact-opening, impact, cabin and water cases.

After the grouped owner incident, the fixture repeats three native hits on the same
street with the Phantom. Limit catch-up to four 120 Hz solves in one native tick.
On overruns the native proxies use the last simulated window with measured motion.
Seated joints preserve their relative pose and velocities when the cabin advances
into that window. Both builds completed the three-impact fixture. Peak wall time
changed from 57.4 to 42.9 ms on 1.0 and from 37.1 to 35.1 ms on 1.2.
The final replay on system Direct3D 8 peaked at 44.0 ms on 1.0.

Released hats also publish the solver pose directly. Their thin-shell contact uses
precise component contacts, and projectile tests use the same world pose as the
visible surface. The earlier floor-position and visual-only corrections were removed.
The final DLL (`ECEDD6CE…`) is verified in Mafia10Fixes. Both dropped-item suites
and the Jolt fixture passed. The traffic and rail fixture passed on final 1.2.
The Motel Clark dog fixtures passed on both builds with `463EBA40…`.
The stationary eight-pellet headwear case passed on final 1.0. The running case
remains unverified because the stock pedestrian stayed at its starting node.
The host repository's audit journal links the run logs.

## 2026-12-06 — Placed corpses and impact latency

The reported body near TruckB is Enemy13C2 in mise09-prejimka. Its scene object is a
visible type-1 C_actor with a complete human rig. The scene script hides one posed
copy and shows another. There is no C_human to emit death, and the base actor's
alive flag remains set. The skeletal provider now adopts a visible, supported lying
rig once its joint binding and pose stay stable across consecutive observations.
It releases the body when the mission hides the model or takes over its pose.
Physics uses the same visible skeleton and shot surface. A native corpse whose
skeleton was missing during the first attempt can now retry when it is ready.

Both labs loaded the shipment checkpoint and exercised the mission's visibility
command on Enemy13C2. Hidden models stayed outside physics. The visible clone took
an oblique native projectile, moved on the ground, released on hide and got a
new body on its next reveal. The offline fixture passed both rigid contact policies.

The grouped-impact profile found synchronous setup in HUMAN_HIT and narrow-phase
work in Jolt's continuous casts. Nearby character models now prepare the cached
rest geometry in small batches ahead of impact. The cooker merges convex contiguous
shell patches without changing the triangles used for projectile hits. Headwear
reuses the cooked shape for its model. Pedestrian impact traces stay queryable in
memory. Enable `pedestrian_trace_to_disk` for the automatic diagnostic files.

Three matched runs on 1.0 system Direct3D 8 measured peak HUMAN_HIT at 10.0–11.3 ms
before and 5.6–5.8 ms after. Peak game-thread CPU time per frame changed from
26.0–27.4 ms to 23.2–24.4 ms. Longest whole frames were 31.5–37.6 ms and
28.1–31.4 ms. See the host journal for the control runs and the indexed frame data.

The final DLL (`EB2EF936…`) passed all 42 item and prop checks per build and
the headwear truck and shotgun carry checks on both warmed roads. The verified
DLL hot-reloaded in Mafia10Fixes, where the story mission remained paused.

## 2026-12-06 — Native magazines and casing contacts

The provider opts in to native reload and ejection debris through MML.
The Colt and Thompson magazine actors and both casing models go through
the common rigid model cooker. Tagged debris can retain a mass below
1 kg. Solid casing contacts are reported after the Jolt step, so the
host can play the original material-specific landing sound.

The clean host and provider passed nine live checks per build, including
the magazine geometry, both casing sounds, road support and impulse wakeup.
Mafia10Fixes loaded provider `C22342D5…` with its paired host.

## 2026-12-06 — Optional F8 control for Tommy

`player_ragdoll_f8` is off by default. When enabled in the Bodies tab, the
loader's F8 hotkey starts a living player ragdoll on foot. A second press
hands Tommy back through the normal get-up path. The hotkey leaves seated
or dead players, paused missions and automatic knockdowns alone.

Eight live checks and the settings layout passed on each retail build.
Mafia10Fixes hot-loaded `9015F4EC…` as generation 2 in PID 26504 and
registered F8 with the setting enabled. Rollback files are under
`MafiaModLoader/build/ragdoll-f8-20261206/owner-before/`.

## 2026-12-06 — Comparison with the December 5 installation

The host journal records the matched retail tests, the Phantom hood
and police forearm investigations, and the loss of the legacy human-hit
event on the model projectile path. See
`../MafiaModLoader/docs/JOURNAL.md`, "Ragdoll comparison with the December
5 installation". Experimental collision changes remain in the audit
backup. Mafia10Fixes still runs the previously installed pair.

## 2026-12-06 — Collision surface and response corrections

The road vehicle's body uses its exterior triangle surfaces. The rotating
tyres use their model-derived convex contact shapes and native rolling
contact data. The solver receives an inertia estimate for the open
exterior surfaces. Occupants continue to collide with the separate
cabin.

The solver calculates the human self-contact mask from the anatomical
rest pose. Overlap during a death animation no longer disables contacts
throughout that body's lifetime. The shared skeletal cook places the
human and dog mass properties at the anatomical centre of mass while
keeping the model-derived contact surface in place.

Dead humans use the mesh triangles with the live bones' skin weights
for procedural projectile hits. The forearm receives the impulse at the
actual intersection while the event retains the palm's label. The SDK
resolves other owners' hit filters and publishes the taken hit after
the provider claims the projectile.

The step keeps at most four collision solves per native tick and
integrates the full tick interval. The offline fixture checks both a
driven car and a freely moving body through six 100 ms ticks.

The projectile query uses the skin palette from the most recent world
draw. The native animator can run between that draw and native shooting.
The mounted cap refreshes its current world transform and transfers its
surface to the physical prop on release.

Retail 1.0 and 1.2 verified both palms, police forearm contact, the Phantom
bonnet, native seat transfer and the Clark's Motel dog. The December 5
control and the new pair passed the lying-spine fixture after solver sleep
and the truck fixture after seating and ground contact. The controlled
shotgun and truck headwear cases passed on both versions. Native debris
retained a single visible casing and the original contact sound.

Mafia10Fixes loaded provider `C434372A…` with host `CA470C20…`. The
exact-pair receipts, timing results and rollback files are recorded in
`../MafiaModLoader/docs/JOURNAL.md`, "Ragdoll release comparison in the
retail labs".

## 2026-12-07 — Ground penetration diagnostics

The previous working-tree experiment lifted a segment after its centre crossed a one-sided floor. Its
synthetic test placed a sphere below the surface and checked the lift. The experiment is backed up and
removed from the build. The reported failure has yet to be captured with pre-step evidence.

The opt-in recorder keeps the latest 16 ground-motion steps for each active human head, chest and pelvis.
An automatic incident includes the step history, native and solver surfaces, contact counts, collider
bounds, the initial joint, and the model joint at the time of the query. These are diagnostic reads
around the existing physics update. The 1.0 and 1.2 labs both logged an intentionally low pelvis
before its first Jolt step. Both also passed the 17 m/s Thunderbird check.

Mafia10Fixes runs the accepted December 5-derived provider with this recorder enabled. The installed
build uses the staged `MafiaModLoader/build/december5-rigid-items-20261206/ragdoll-source/` tree
and the existing paired host.
See the [loader journal](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--ragdoll-ground-contact-recording)
for the exact install, receipt, and rollback paths.

## 2026-12-07 — Mission-placed corpses on the accepted physics build

The visible body next to TruckB is Enemy13C2, a type-1 scene model with prefixed human joints. It has no
C_human death event. The previous adopter inspected only the model's visibility flag, could retake a pose
given back to a script, and routed generic actor hits through human-only SDK paths.

The new scene binding checks ancestor visibility, a complete stable lying rig and native ground support
under both the pelvis and upper torso. It stores the local transforms supplied by the mission and the
last pose written by the mod. One SDK batch writes the root and skeleton. A changed local pose gives
control to the mission until the next observed hide or replacement. Hide and unload restore the authored
transforms when the mod still owns them. Scene bodies use the projectile provider directly. The
December 5-derived build uses its anatomical collision shapes and the newer build retains its skinned
projectile surface when available.

Both retail labs checked the visible movement from a native projectile, authored root restoration on
hide, scripted translation without reacquisition, a second reveal, and adoption after a visible
hot reload. Both passed the Thunderbird road impact check. Mafia10Fixes adopted the owner's Enemy13C2
in place after loading provider `26D60F20…`.
[Exact installation and backup](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--mission-placed-corpses-restored).

## 2026-12-07 — Cylindrical casing contacts

The brass and shotgun casing prisms now supply the dimensions of Jolt
cylinders with matching axes and centres. The cylinder is shared by the
solver and projectile rays. A supporting side contact supplies a torque
opposing axial spin, bounded by the estimated normal load and by the
angular impulse needed to stop. Airborne cases retain their ordinary
angular damping.

Both retail labs passed the real ejection, native pellet and ten-pellet
spread, casing-to-casing collision, rolling and rest checks. The exact
December 5-derived build was verified in Mafia10Fixes as generation 2 of
PID 13704. [Loader validation and rollback](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--cylinder-contacts-and-projectiles-for-casings).

## 2026-12-07 — Casing cube hotkey

Ctrl+Shift+F9 places 50 brass casings in a 20 cm cube a metre ahead of the
drawn camera. The hotkey uses the loader's batch API and the existing
cylinder provider. Both retail labs verified the keyboard shortcut, a
second upward-facing spawn and the shared debris cap. The tested host and
provider were installed together in Mafia10Fixes.
[Loader validation and rollback](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--camera-relative-casing-cube-hotkey).

## 2026-12-07 — Three-metre casing cube and accumulation

Ctrl+Shift+F9 places the centre three metres along the rendered aim.
The loader retains spawned and ejected casings for the mission. Both retail
labs verified the distance while looking level and upward and retained all
150 cylindrical bodies after three presses. The verified pair is installed
in Mafia10Fixes.
[Loader validation and rollback](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--three-metre-casing-cube-and-accumulation).

## 2026-12-07 — Parallel Jolt for dense debris

Use three Jolt worker threads with the game thread's floating-point controls.
The listener synchronizes the shared records updated by contact callbacks.
Both retail labs measured the 650-casing workload and checked live ejection,
projectile and collision behavior, including the hidden truck impact.
[Measurements and deployment receipt](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--parallel-jolt-and-the-thompson-contact).

## 2026-12-07 — Contact capacity and debris diagnostics

The fixed 5,000-cylinder fixture overflowed the Jolt contact caches and
constraint storage. Use 65,536 body pairs, 32,768 contact constraints
and 32 MiB of temporary storage. The replay completed all 96 steps
without a dropped-contact error with those budgets.

The existing ground trace now captures a vehicle-assisted casing
floor crossing. The dropped-item query carries the first and deepest
ragdoll contact when tracing is enabled. Both additions are observational.
[Benchmarks and incident evidence](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--weapon-contacts-wheel-crossings-and-5000-casings).

## 2026-12-07 — Contact surfaces for loose rigid models

Require a closed convex boundary before replacing visual triangles with a
solid hull. Cook open and concave components as thin contact surfaces.
The roof regression casts through an open underside and compares the
closed control. Ordinary props use the native physical actor's bullet
impulse per damage unit. The active provider applies the native
dropped-object shadow receiver mode through the loader.
The provider removes cached stationary copies of visuals at handoff.
Optional ground-contact tracing records the original pose, the first
crossing and the source of the solver support. It identified a separate
stale scenery model for the intact booth in both retail builds.
[Booth measurements and installation](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--loose-rigid-model-surfaces-shots-and-shadows).

## 2026-12-07 — Contacts with moving vehicle meshes

Jolt's linear cast is driven by the cast body's translation. A road or rail
vehicle's posed mesh could move through a sleeping loose body between
contact samples. Query loose bodies along the vehicle's motion and sweep
their existing colliders in the vehicle frame. Subdivide angular motion
for the shape queries. Feed the first approaching manifold outside Jolt's
usual speculative range to its constraint solver for that update. Preserve
the entry normal while validating the pair, including when a cast of the
item against the already-advanced vehicle reports a separating hit from
the other side of a panel. Car mass, ordinary floor contacts and the
world's step schedule stay in the shared solver. Cartridge cases use their
existing fitted cylinder in the sweep.

The world-step fixture reproduces the missed contacts with a model-cooked
4 mm panel and a sleeping cylinder. Both bodies receive contact from a
road vehicle at 23 and 35 m/s, a kinematic rail vehicle, and a vehicle
rotating in place. The off-path body remains stationary.
[Live checks and measurements](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--loose-rigid-contacts-with-moving-vehicles).

## 2026-12-07 — Native walking and impact audio for rigid props

The model provider answers Tommy's native walking queries using the same rigid
colliders used for scenery and ragdolls. Only SDK props and adopted native scene
objects participate. The walking reaction uses the actual contact point and the
body's effective mass. A lighter body can move, and a heavy body stays solid
under the game's ordinary walking and support checks.

The provider submits each frame's strongest new impact to the host. This path
is shared by dropped inventory, props, fragments and weapon debris. The host
selects the native sound and tracks the voices. Both builds passed the walking
and fall-audio fixtures and the world-step regression suite passed offline.
[Runtime evidence](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--native-walking-and-impact-audio-for-rigid-props).

## 2026-12-07 — Swept rigid contacts and non-finite state

The shared vehicle sweep now calls Jolt's contact-point reducer only for
manifolds larger than four points, matching Jolt's ordinary collision path.
With a single point the reducer could previously access a nonexistent second
point. Both retail builds accepted the original contacts through road-vehicle
passes over the mission 11 fragments without reporting a non-finite state.

`rigid_nonfinite_trace` checks loose bodies and vehicle proxies before and
after force application, before Jolt, between substeps, after Jolt and after
rolling resistance. The bounded incident record contains numeric state and
contact IDs. `debug_rigid_draw` displays the nearby Jolt colliders from the
actual shape triangles and solver pose. Both settings default to off.
[Reproduction and validation](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--non-finite-rigid-bodies-during-vehicle-contact).

## 2026-12-07 — Solid concave model collision and native crate handoff

Closed concave model components are partitioned by their own surface
planes into convex cells. The cooker checks the summed cell volume
against the authored surface before accepting the collider. The open
roof fixture keeps its opening and the closed concave bin fixture keeps
its recess, solid walls and floor.

The loader hands over the native `C_box_new` class through the existing
rigid provider. Both retail labs transferred the mission 11 crate stack,
recorded ragdoll contact and restored its native primitives on unload.
The native `popel01` barrel uses 12 solid convex cells with its authored
volume and moves clear on a Thunderbird impact.
[Retail results](../../MafiaModLoader/docs/JOURNAL.md#2026-12-07--native-crates-and-solid-concave-props-in-jolt).

## 2026-12-15 — Restore the installed physics baseline as 0.1.74

The [comparison and geometry evidence](ACCEPTED_PHYSICS.md) cover the two
0.1.73 variants and the selection from each. The reference DLL and the
candidate each passed 54 checks per build for F8, car contacts, the hidden
truck, walking over a body, the lying spine and model anatomy.

The visible human model now supplies triangle queries separately from
the anatomical contact solver. Retain the SDK grip service, adoption
retry, prefixed skeletons, sleeping translation checks, scene-body
ownership and diagnostics. Pair with the updated host for late unload.
The old host left the native dead sphere missing after the mod unloaded.

The final pair passed 41 checks per retail build in the two drop cases
and another 89 per build for SDK clients, joint limits, F8, vehicle and
pedestrian contact, mission props and booth fragments. Each build also
passed the sleeping-body contact and unload test, the Enemy13C2 scene
test and a Free Ride road impact. These are targeted checks.

The paired road runs used the same Bolt-Thrower approach and one target.
Wall time p95 in a single concurrent run went from 18.513 to 18.989 ms
in 1.0 and from 18.652 to 19.006 ms in 1.2. These measurements do not
establish a performance improvement or identical trajectories.

SHA-256 of the live modules checked in the owner's game:

- Host `35703a312afbac769a838f03da80cde465b9a5b7be04b0ce07d2468bec561f36`
- Mod `fc57d31a6edbe66295b6124c246614a23353002e44758532006f022808955e22`
