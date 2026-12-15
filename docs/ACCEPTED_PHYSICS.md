# Ragdoll 0.1.74 physics baseline

Tested with [MafiaModLoader f34bc81](https://github.com/PashOK7/MafiaModLoader/commit/f34bc81fef3e535825914f2e8190409f6ee11af3).

Two different 0.1.73 builds existed. The accepted reference is the installed December 5-derived build with the December 7 rigid-body, ground recorder and scene-body changes. Its DLL SHA-256 was `1de285533af2ed66f57f9de67829371bde31257b546d33c0f21b197f491c05f9`. The PDB matched the archived sources for all 45 mod files it referenced. The comparison used the 20 differing source files in [473de1d](https://github.com/PashOK7/mafia-ragdoll-mml/commit/473de1d6e45b9193cbb4b6b7154479c3d0279746), plus the configuration, tests and packaging. The old staging output contained a stale manifest. The installed manifest, source manifest and working DLL identified the reference.

## Decisions

| Files in src | Result and reason |
| --- | --- |
| jolt_world.cpp/.h, smoke.h, vehicles.cpp/.h | Keep the reference vehicle parts, winding, per-part revision and surface flags, mass volume, cabin motion and adaptive stepping. A four-step cap can undersample the distance a fast mesh travels relative to a narrow limb. |
| articulation.h, jolt_ragdoll.cpp/.h | Keep the anatomical shapes, inertia, starting pose, muscle response and contact filter. Keep the public grip provider, which creates constraints only on a client request. Report actual excluded pairs in the inspector. |
| ragdoll.cpp/.h | Keep the original skeleton calibration. Resolve prefixed bones on lookup failure. Check the root and pelvis before skipping a sleeping pose write. Track draw revisions for hit queries. |
| core.cpp/.h, main.cpp | Keep the reference pedestrian capture and world update. Retry failed adoption after a second or on a model change. Keep the scene actor out of human car extraction. Suspend native moving proxies only while Jolt owns a dead ground human. Keep SDK grip registration and the optional pedestrian disk export. |
| model_physics.cpp/.h | Retain shared rigid cooking, drag, floor support and response. Use a separate skin query with a cached joint palette for human hits. Skin queries create no Jolt shapes, change no masses and install no permanent contact exclusions. Avoid speculative preparation of nearby living actors. |
| dogs.cpp | Keep the original articulated dog contacts. The alternate geometry changes contact and hit surfaces together. |
| hat_fit.h, headwear.cpp/.h | Keep the installed fit, slide, release and detached dynamics. Refresh the query when the band slides and exclude the detached mount. The experimental side-load release curve and alternate floor response affect motion. |
| dropped_items.cpp | Retain the installed visual floor clearance and expose rejected rigid models in the diagnostic response. |

`model_geometry` reports availability of the character's model query. `contact_geometry` identifies the solver shapes. The ground recorder has its own setting. The optional `pedestrian_trace_to_disk` flag defaults to false. The manifest now distinguishes this build from both variants of 0.1.73.

## Rigid geometry evidence

In both retail games a dropped model remained native. The reference rejected a 148-face component. Its mesh volume was 0.000207999512 m³ and the double-precision partition filled 0.000207999556 m³. Five of 49 hulls failed in Jolt. The cooked sum of 0.000207144365 m³ exceeded the allowed relative error. A uniform change of scale still left a thin cell of another component unresolved.

Each convex cell now uses a local orthonormal basis with separate spans along its axes. Jolt builds the hull in normalized coordinates. Its child shape restores the dimensions, orientation and offset. The original 0.1% total volume gate remains. The diagnostic includes the mesh, partition and cooked volumes.

A separate four-face component had matching edges but essentially zero volume. Opposite sides of a flat panel can be triangulated on different diagonals. The cooker checks planarity and gives one side the normal shell thickness. The regression verifies the resulting volume, a small offset concave bin and the full-size bin's wall, floor and recess.

## Repeating the checks

Build the mod and the four offline targets with the x86 release preset.
Run `ragdoll_world_step`, `ragdoll_pedestrian_motion`, `ragdoll_pedestrian_position` and `ragdoll_trunk_axes`.
The world test combines both sets of regressions. It measures shin motion
at 23 m/s and 60 Hz and 35 m/s and 30 Hz, low hood clearance, openings,
rotating panels, long ticks and free flight. All four executables passed.

With the paired loader, mod and SDK probe in the two retail labs, run
these filters from the loader checkout. Use the profiles configured for
the labs.

```text
python tests/game/run.py corpse_and_grounded_weapon native_drop_lifecycle --game 1.2 --game 1.0
python tests/game/run.py ragdoll_car_impact ragdoll_contacts lying_spine_limits model_rest_anatomy ragdoll_audit.player_f8 officer_forearm sdk_interop phone_booth_fragments native_mission_prop --game 1.2 --game 1.0
```

In the mod checkout run each of `tests/check_rest_contact.py`,
`tests/check_scene_corpse.py` and `tests/check_road_impact.py` with
the build number as its argument. Start the scene corpse test with
the lab closed and the documented mission save available.
See the [results](JOURNAL.md#2026-12-15--restore-the-installed-physics-baseline-as-0174).
