# saves

The reference copies of every quicksave the farm flies, and the craft files
they were built from.  **These are the source of truth, not the copies inside
`testInstances/ksp*/saves/default/`**, which drift.

    testInstances/syncSaves.sh check           # does every instance match?
    testInstances/syncSaves.sh push            # make them match
    testInstances/syncSaves.sh pull 0 qs_new   # adopt a save made on ksp0

A new save made on one instance (`spaceplane/tools/entrysave.py`,
`tools/savegen.py`) is `pull`ed here, committed, and `push`ed to the farm.
The `ksp.toml` recipe (`syncSaves.sh push-here`) pushes these into every new or rebuilt clone.

**Derived saves are not tracked.**  The saves `derived.txt` lists are
`tools/savegen.py` outputs from a tracked source save (byte-identical on
regeneration); `syncSaves.sh check` and `push` rebuild them first, so they
appear here after either.  Add a savegen-made save as a line there, not as a
file.

Read off each save's active vessel (part count, situation, altitude):

| save | vehicle | state |
|---|---|---|
| `quicksave`, `qs_hot`, `qs_cold`, `qs_steep`, `qs_north` | booster, 18 parts | flying at 21 km, after stage separation |
| `qs_shuttle`, `qs_shuttle_inc`, `qs_shuttle_high` | Mk3 shuttle, 30 parts (`craft/SPH/Untitled Space Craft.craft`) | orbit, 87 km |
| `qs_shuttle2`, `qs_shuttle2_inc`, `qs_shuttle2_high` | Mk3 shuttle **with twin wingtip fins**, 31 parts, 37.95 t (`craft/SPH/shuttle.craft`, the user's 2026-09-30 rebuild): the single tail fin replaced by two Big-S tail fins on the outer elevons, canted 15 deg out, mirror-deployed | orbit, 87 km. **Spliced**, not flown up: the new craft's parts (launched on ksp0, saved) put into `qs_shuttle`'s vessel with its flight state (fuel 787.5/962.5, gear retracted, temperatures, crew), so UT, orbit and fuel equal `qs_shuttle`'s; `_inc`/`_high` by the same `savegen.py` recipe, orbits identical to the old shuttle's |
| `qs_shuttle2_{,inc_,high_,ecc_}rigoff` | twin-fin shuttle, rigid attachment off on the delta wings | orbit: 87 circular / inc 2.5 deg / 87x193 km / **ecc 77x135 km** (`savegen.py --source qs_shuttle2_rigoff --prograde 30 --radial -70`, 2026-10-09; the earlier ecc save had its periapsis at 69 km, inside the atmosphere, and was replaced) |
| `qs_heavyshuttle_rigoff` | the user's live **Heavy Shuttle** (63 parts, ~70 t full, stock + Breaking Ground hinge), Rhino-powered | orbit as `qs_shuttle2_rigoff`: its vessel block from the live `persistent.sfs` (after LOG15006) put in place of rigoff's shuttle, with rigoff's `ORBIT`, situation and position, LF/Ox at LOG15006's 2560 units (70.37 t), surfaces undeployed, gear retracted, Gear/Brakes groups off -- the live save was taken after landing with the ground spoiler out and the gear down (2026-11-01) |
| `qs_heavyshuttlebooster` | the **Heavy Shuttle's booster** from the user's live FMRS flight ("Heavy Shuttle Probe": 13 Vectors, 24 Vernors, 12 airbrakes, no legs, 227 t), with the orbiter 37 m away; `boosterland/` flies it (`testInstances/fly.sh N --save qs_heavyshuttlebooster`) | after separation, 22 km, ~24 km from the pad, Mach 3. The live `FMRS/krpclab_boostback.sfs` of LOG15102 (2026-11-01) with **every Kerbin orbit's `LAN` rotated -9.8916 deg**: the farm loads the unedited file 10 deg east of where the live game put it (130 km from the pad), same UT and orbit. Check `pad=` on the log's first line reads ~24 km |
| `qs_finbooster` | the user's **6-fin booster** (13 Vectors, 24 Vernors, 6 airliner tail fins, no airbrakes) | after separation: the live `FMRS/krpclab_boostback.sfs` of LOG15543 with the Kerbin `LAN`s shifted -0.124 deg (journal 2026-11-10) |
| `qs_finbooster2` | the user's **modified fin booster** ("Heavy Shuttle": 13 Vectors, 36 Vernors, 6 airliner tail fins at the top as brakes, 2x Size4.Tank.02 + .03 + .04, no legs) | **since 2026-11-18 evening: the farm ascent's separation** (`qs_stack_fin`, `HANDOFF=booster,SEP_SAVE=fin2sep`, ksp3, LOG17918, asc-1118): 18.6 km, 22.3 km downrange, 874/441 m/s, 168.9 t propellant, staged where `budget.recovery` lands it with 23.3 t (reserve 21.1). Its own booster flight LOG17921 landed 2 m out. Rebuild: fly that ascent (`ascent/tools/srot.sh`, SAVES_LIST=qs_stack_fin) and copy `testInstances/ksp<n>/saves/default/fin2sep.{sfs,loadmeta}`. Before: the live LOG16184 separation (ran dry), in git history |
| `qs_finbooster2_legs` | `qs_finbooster2` with **six LT-2 legs** (qs_heavy's, same rotations) on the EnginePlate4 at r 2.70 m, y -31.77 (heavy's leg offset from its plate and engines, on a 5 m plate); +0.6 t. For testing the leg code on this airframe (the user, 2026-11-18). Rebuild: `boosterland/tools/splicebooster.py --legs-from saves/qs_heavy.sfs --legs-on EnginePlate4 --leg-radius 2.70 --leg-y -31.77 --state saves/qs_finbooster2.sfs -o saves/qs_finbooster2_legs.sfs` | as `qs_finbooster2` |
| `qs_finbooster3` | `qs_finbooster2` with the live separation's propellant: +53.4 t of LiquidFuel/Oxidizer (9:11 by units) spread over each tank's free space, 284.0 t as LOG16697 separated (2026-11-14) | the same state as `qs_finbooster2`. Made because `qs_finbooster2` runs dry at 122.65 t 30-140 m up (pf1-1114): fly touchdown and burn work on this one |
| `qs_finbooster4` | fin2's booster from `qs_stack_fin`'s farm ascent (LOG17537, the ascent's `SEP_SAVE` under `HANDOFF=booster`, measured booster drag): 287.1 t, 164.6 t propellant, staged where the ascent's budget says it lands with 7.7 t over reserve | just after separation, 21.2 km, 20.3 km downrange, 822 m/s away, 516 m/s up. LOG17538 flew it to 14 m, 0.9 m/s, 19.8 t left (2026-11-17) |
| `qs_shuttle2_fwdwing_rigoff`, `_fwdwing09_rigoff` | `qs_shuttle2_rigoff` with both delta wings (and their elevons, fins and main gear) moved **0.6 m / 0.9 m forward** -- the same parts, less stability margin in pitch and yaw | orbit as `qs_shuttle2_rigoff`; the low-margin test airframe (the user, 2026-10-20: "make craft flyable with minimum stability margin"). Rebuild: shift `position` y by +0.6 on every `wingShuttleDelta` and its children in the vessel block |
| `qs_shuttle2_i90low_rigoff` | twin-fin shuttle, rigid attachment off | orbit: **70.23 km circular**, inclination 90 -- the live LOG10020 orbit (grazing entry); `qs_shuttle2_i90_rigoff` with the vessel's SMA and `alt` hand-edited (2026-10-12) |
| `qs_shuttle_cone` | Mk3 shuttle | flying at 11971 m, 221 m/s, already at -8 deg alpha in a 33 deg dive (taken from LOG3028's cone): an upset-recovery state, not a cone arrival |
| `qs_shuttle_final` | Mk3 shuttle | flying at 2972 m, 63 m/s -- near the stall; taken from LOG3029's cone |
| `qs_shuttle_low` | Mk3 shuttle | flying at 14913 m, 231 m/s, 150 m/s down, Mach 0.8, 23 km from the runway in late GLIDE: the landing chain (cone, approach, flare) from one repeatable state. Taken 2026-09-29 from defaults LOG3765 (`e1a9838c`), which landed 742 m from the midpoint with 23 parts |
| `qs_stack` | "shuttle first complete test flight", 70 parts, 366.8 t: the heavy booster (five Vectors, 264 t, legs, airbrakes) under the Mk3 shuttle (Rhino, 101 t) | on the pad, PRELAUNCH. The live game's FMRS `before_launch.sfs` of 2026-10-18, **with the three gears' autostrut Grandparent instead of Heaviest** (2026-10-19: Heaviest strutted the wing-mounted gear to the booster's S3-14400 and the delta wings broke off at separation on ~11 of 12 flights; 0 of 12 after). `ascent/` flies it |
| `qs_stackorb` | the `qs_stack` orbiter alone, 32 parts, 30.51 t: flown to orbit by `ascent/tools/stackfly.py` on ksp0, cargo bay opened and the TD-18 fired to drop the two Large Holding Tanks (30 t of ore) as the user did live, debris vessel deleted from the save | orbit 81 x 79 km, equatorial (2026-10-20). The airframe of the live LOG12759 tumble; `spaceplane/` flies it |
| `qs_stackorb_live1028` | the `qs_stackorb` orbiter with the live 2026-10-28 flight's orbit, UT and propellant (292 units LFO, from the live `krpclab_main.sfs` of 17:14) and **the cargo bay open**, as the live flight started (the user closed it by hand later, so LOG14776 planned on a bay-open aero table: CdA 7.4 v 3.2 at Mach 2, `closedPosition = 1` so `animTime = 0` is open). Before `CLOSE_BAYS_ON_START` it flew 6/6 into the cone 33-62 km short with the bay left open | orbit 80.6 x 79.4 km. Rebuild: transplant the vessel's `lat/lon/alt/hgt/nrm/rot/lastUT`, `ORBIT` and the game `UT`, then the resource amounts by part, from the live save into `qs_stackorb`; the Mk3 bay's `animTime = 0`, `animSwitch = True`, `animSpeed = -1` |
| `qs_stack_small` | "Untitled Space Craft" (`craft/VAB/`), 41 parts, 73.9 t: the 18-part booster (one Vector, 59.5 t, no legs) under a Mk1-3 pod with a Cheetah (14.4 t); Jebediah in the pod (launched uncrewed, the upper stage had no control source once the booster's probe core left) | on the pad; `launch_vessel` + `save` on ksp1, 2026-10-18 |
| `qs_stack_stretch` | `craft/VAB/stack small stretched.craft`, 42 parts, 91.9 t: `qs_stack_small` with a second X200-32 in the booster (77.5 t), liftoff TWR ~1.04 | on the pad; `ascent/tools/stretchcraft.py`, launched and saved the same way |
| `qs_stack_fin` | the user's live "Heavy Shuttle" (`craft/VAB/Heavy Shuttle.craft`, 2026-11-14, 126 parts): fin2's booster (13 Vectors, Size4 tanks .02x2/.03/.04, booster key `4507e5...` in `dragCurves.json`) under the Mk3 shuttle | on the pad; `launch_vessel("VAB", "Heavy Shuttle", "LaunchPad")` + `save` on ksp1, 2026-11-17 |
| `qs_prop` | the user's live **prop plane** ("Untitled Space Craft", 108 parts, 12.8 t: four EM-32S rotors with four R-25 blades each, a KAL-1000 on the throttle, 32 solar panels, an RTG, 55 EC); `propPitch/` flies its blades | landed on runway 09, brakes off; KSC **sunrise** (panels 1.5 EC/s: the rotors starve). The live `prop.sfs` of 2026-11-02 |
| `qs_prop_noon` | the same plane | `qs_prop` warped +5100 s on ksp0 (panels 53 EC/s), saved: **fly this one** |
| `qs_warbird` | the user's **Electric Warbird** (`craft/SPH/Electric Warbird.craft`, 31 parts, stock + Breaking Ground: one rotor with two large fan blades, 8 RTGs, a KAL-1000); `airplane/` flies it, propPitch on the blades | flying level at 101.8 m, 200.6 m/s, heading 090 over the water east of KSC, gear up, **full throttle**. Flown there from runway 09 by `airplane/tools/airstart.py` on ksp2 (2026-11-05): an edited air-start save carries a rotor at rest, which never spins up at speed |
| `qs_s2_e42`, `qs_cargo_e42` | twin-fin shuttle (`qs_shuttle2_rigoff`) / cargo shuttle | flying at 42 km, Mach 6, in the glide: `spaceplane/tools/stepbench.py --air` bench saves, taken with `entrysave.py --alt 42000 --low 40000` on 2026-10-21 (0.7 + stock surfaces) |

The old spaceplane (`qs_plane` and its family: entry, cone, ladder and
orbit variants, `craft/SPH/spaceplane.craft`) was retired 2026-10-03 and its
saves removed 2026-10-18; `git log -- saves/qs_plane.sfs` recovers them.

`craft/` is copied from the live install's `saves/default/Ships`.  The VAB
file's role is not recorded; check its parts before relying on it.
