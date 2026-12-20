# propPitch HANDOFF -- read with ../../HANDOFF.md, rewrite in place

## 2026-12-20: ported to kRPC 0.9.0 (client + server), **not flown**

Only breaking 0.9.0 change propPitch's code path hit: `Connection.get_call` returns a `Call`, so
`common/krpcbatch.batch` now appends `call._message`. Everything else (add_stream, `_session.call` hooks in
rpccount/farmflight, `_transport._socket`, partmodule, PartField) checked against the 0.9.0 client source.
`krpcSetup.sh` is 0.9.0 (cache `.krpc090/`; its running-game guard now ignores other projects' instances);
clients in both venvs are 0.9.0, servers already were. Offline suites pass (propPitch 30, common 72).
Live smoke blocked: `~/minisystem` held the RAM. Next: `./propPitch/tools/propfly.py --instance 0` when the farm
has room. Other pilots (spaceplane, boosterland, ascent, airplane) not ported (the user flies FAR now): they
still use removed/changed 0.9.0 API (e.g. `Part.add_force`, `Orbit.orbital_speed`) until rewritten.

## 2026-12-17: stacked motors (two motors, blades on the top one)

Code committed, unit tests pass, **not yet flown**. Before: the model used only the blade motor's rpm (about
half the real speed when stacked). Now `bladeModel.couple` sums the coaxial motors under each blade disc (sense
from `rotateCounterClockwise` vs `inverted`, Assembly-CSharp `OnVisualizeServo`); torque cap = the chain's least.

Bench (12-17, LOG18119-21, rigs from `tools/benchRig.py`): all build and clamp; `stacked:` lines read 2x / 0x.
**The bottom motor never turns** in my stacked rigs (current_rpm ~0 at target 30, both motors identical fields,
engaged, unlocked, also with the top motor off); blade spin measured from blade positions = the top motor's
alone (30 at 30+30). Single rig: 460. Cause unknown: hand-edited craft or the game. `J` reads 0 on a clamped
craft, so thrust can't be measured on this bench. So the fix is unverified, and where a bottom motor does not
turn the model (targets = 2 x rpm) is worse than before.
Next: needs a stacked craft the user built in the editor (.craft) on which the bottom motor does turn.

## 2026-11-04: propPitch -- the prop brake's tip limit; props stopped when still; torque counter deleted (fingerprint `ca612601`)

The tip limit and the stop when still are defaults (below); **the
reaction-torque counter (`TORQUE_COUNTER`, the spin-sense probe, the trims,
the log's `trim=`) is deleted** at the user's request (it read 0.00 on the
only craft it flew). `PropPilot` takes a `gui` so the airplane pilot can run
it. Read `propPitch/CLAUDE.md` and `docs/propPitch/journal.md`.

**What changed (all defaults):**
- `BRAKE_TIP_LIMIT` (`propPitch/tipping.py`): on the wheels, the braking
  thrust is bounded so every wheel stays down with `BRAKE_TIP_MARGIN` 0.5 of
  gravity's restoring moment, from the moment about the foremost/rearmost
  contacts (gravity, measured aero force, the thrust line's height over the
  CoM). Past the balance point the bound is the balance. Hill-climb
  backstop: halves on a contact off the ground 0.25 s or pitch rate > 10
  deg/s, rises 0.25/s; where no bound can be computed it climbs from 0 at
  0.1 g/s. Log `tip=`; events `tip:`.
- Still (|v| < 0.5 m/s): every rotor at 0 rpm with its brake latch set,
  until 2 m/s (`BRAKE_RESUME_SPEED`); `mode=brake-stop`.
- `propfly --wheel-brakes P`; `tools/brakesum.py`.

**Measured (farm, qs_prop_noon):** bound ~-17..-25 kN at low speed, ~0 from
55 m/s. Braked from 33-38 m/s it stopped intact in 8-9 s (LOG15245/15246).
From 55-75 m/s it slides and hops whatever the props do; a plain throttle
cut there breaks up 4/6 (LOG15249-15254): the airframe under the harness.

**Not measured:** the tip limit on a wide wheelbase or props below the
CoM; the brake live.

**Next:** the user flies it live. Then: re-find after a lost part (still
ObjectDestroyedException); a harness that can fly this plane past 55 m/s.

**Traps paid:** "no bound on this side" must never mean "unlimited"
(LOG15225-15230). A bound extrapolated through a filtered acceleration lies
after a 1000 kN thrust swing (LOG15233). The fallback must climb from zero
(LOG15221). A propfly launch of six with an inner `&` returns at once: wait
on the `ROT DONE` marker.
