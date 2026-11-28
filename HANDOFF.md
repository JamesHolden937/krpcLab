# HANDOFF -- read this first, rewrite it last

**Split per pilot (2026-11-18, to cut tokens):** this file holds only what every session needs. Each pilot's
state is in `docs/<pilot>/handoff.md`: read the one for the pilot you will work on, and **write that pilot's
section there, not here.** Only cross-pilot items go here.

| pilot | file | last worked | where it stands / next |
|---|---|---|---|
| boosterland | docs/boosterland/handoff.md | 2026-11-18 22:00 | plan, not started: flip throttle u=max(0,(q*max(M/q)-Tc)/G) at boostback end; first fix gimbal read as 0 (locked); farm down |
| ascent | docs/ascent/handoff.md | 2026-11-28 | 0.8.0 smoke reached orbit (LOG18029); in-flight saves broken by new MiniSystem |
| recon | docs/recon/handoff.md | 2026-11-18 | QUDRAC flies the mission; blocker: nose slam at main-gear contact; not pushed |
| airplane | docs/airplane/handoff.md | 2026-11-08 | crash guard deleted; screening batch to re-fly on 4 instances; not pushed |
| propPitch | docs/propPitch/handoff.md | 2026-11-04 | tip limit + stop-when-still defaults; the user flies it live |
| spaceplane | docs/spaceplane/handoff.md | 2026-11-01 | APPROACH_BEST_LD deleted; next: fly heavy-1101 |
| tooling | docs/handoffTooling.md | 2026-11-28 | kRPC 0.8.0 release in; WaypointManager crashed farm flight loads (stripped); kspSim port on branch kspSim080 |

Farm state: MiniSystem and Retooled since 2026-11-06 / 11-13 (banner at the top of CLAUDE.md). Retooled flights
start at LOG16368; earlier ones (stock 1.12.5) are not comparable.

## 2026-11-18 evening: logs written unpadded (common/logbook.py)

`Logbook` now strips column padding from every line (`[3575.76] COAST alt=16697 vs=-574.8`, not
`[   3575.76] COAST        alt=   16697 vs= -574.8`): ~6 % fewer bytes, nothing lost. The user never reads the
logs; they are for Claude. Every reader in the repo already matched `key=\s*value`; logsum, budgetcheck, burnplan,
replay, shapetrack, flightsum give identical output on tightened copies. **Readers must not assume fixed columns.**
Key=value per line was kept on purpose (grep by key, no column counting). Read logs through the pilots' summary
tools, not raw.

## Cross-pilot: kRPC 0.8.0 release (2026-11-28, task "get everything working on 0.8.0")

Done and committed (9c34218): release installed everywhere (`tools/krpcSetup.sh` replaces krpcmain.sh;
`.krpc080/`); ascent on the release's MechJeb layout (names checked against the stubs, unflown until the smoke);
rpccount + `farmflight.bounded` hook `Session.call` (stubs bind `_invoke` at connect: wrapping it saw nothing;
both verified live); fastclient deleted (PyPy +0.04-0.1 ms client CPU a call); launcherMod's reflection cache
deleted; farm keeps only the TCP server; **WaypointManager stripped: it crashed every flight load** (rc27, rc29).
Flight loads verified after.

**Smoke done (11-28, smoke080c/d/e, LOG18025-18037): no kRPC 0.8.0 break found.** ascent to 81 x 79 km orbit
(LOG18029); spaceplane landed 67 m from runway midpoint, 31/31 parts (LOG18030); propPitch 287.6 m/s, then hit
terrain (LOG18028); airplane upset at engage, rotor at 25/213 rpm at load, hit the surface in both flights
(LOG18026, 18032; cause not established); booster ran every phase, no RPC errors, but see below.
(`smoke080b` flew nothing: farm not started.) `quickfly` needs `--rpc-port/--stream-port`; `--instance` does not set them.

**BLOCKER for in-flight saves: the farm now runs the new MiniSystem** (the live game's, changed 11-25/26:
F=0.0237, Kerbin sidereal day 19224.9 s, was 21349.47; farmSync copied it today). qs_fin2live1118 loads 383 km
from the pad; 4/4 destroyed 265-282 km out (LOG18034-37). Results and kspSim models from before are not
comparable. Open for the user: pin the farm to F=0.2 or remake the reference saves. CLAUDE.md's banner is stale.

Live game and farm moved rc27 -> rc29+ today (farmSync updates the live game even with --check). farmSync refuses
(exit 3 -> farmlaunch 77) if the farm is up when the live build moved: `testInstances/stop.sh` first. First boot
after a re-clone "hangs" 120 s a few times while caches build (start.sh recovers).

**Then, in order:**
1. kspSim: port is on branch `kspSim080` (worktree `.wt-sim`, 61fccf4, untested): merge to main once the farm is
   stopped, run `.venv-pypy/bin/python -m unittest` (and CPython), fly one kspSim flight
   (`logs/kspsim-missing.txt` lists new RPCs it lacks), port or delete `kspSim/tools/krpcproxy.py` (0.7 wire),
   `tools/services.py --json` lacks the `internal` flag; `services.bin` is already re-recorded from 0.8.0.
   `kspSim/attitude.py` still models 0.7's autopilot (not ported to #1191/#1348): a known fidelity gap, not a break.
   Update kspSim/CLAUDE.md (lines ~25, 46, 165-167 name fastclient / 0.7).
2. `git worktree remove .wt-sim`; mark docs; final commit and push.
3. Tell the user: live game's START SCRIPT / panel under the release unexercised; `~/.cache/bazel` (17 GB),
   `~/bazelisk` and `.krpc070/` are no longer needed (theirs to delete); live game may also hit the
   WaypointManager crash (unknown: only the stripped farm copy was seen).

## Traps from before (still true)

- Read the save name off each log before comparing.
- A `&&` chain ending in `| tail` commits on a failing test -- check the
  suite's own exit status.
- landsum drops some logs; for outcome counts use the harness lines in
  `logs/rot-*.txt` joined to each log's `config:` line.
- kspSim has no `qs_shuttle2_rigoff` model; its subsonic lift is wrong (gap
  8) -- don't screen cone energy there.
- Six fresh instances put 10-17 GB into zram at boot; 4 cycles reach ~22.
- Kill sims with `pkill -f "kspSim[.]run"`.
- `warp_to` is blocking: the panel does not answer during it.

A global SessionStart hook (`~/.claude/hooks/pushOnStart.sh`) pushes
unpushed commits at session start; read its `pushOnStart:` message.
