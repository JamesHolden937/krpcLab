# HANDOFF -- read this first, rewrite it last

**Split per pilot (2026-11-18, to cut tokens):** this file holds only what every session needs. Each pilot's
state is in `docs/<pilot>/handoff.md`: read the one for the pilot you will work on, and **write that pilot's
section there, not here.** Only cross-pilot items go here.

| pilot | file | last worked | where it stands / next |
|---|---|---|---|
| boosterland | docs/boosterland/handoff.md | 2026-11-18 22:00 | plan, not started: flip throttle u=max(0,(q*max(M/q)-Tc)/G) at boostback end; first fix gimbal read as 0 (locked); farm down |
| ascent | docs/ascent/handoff.md | 2026-11-28 | ported to kRPC 0.8.0 MechJeb layout; smoke080c flying |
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

`smoke080b` (11:11) flew nothing: `run.sh` did not start the farm (fixed).
**In flight:** detachjob `smoke080c` (launched 11:27, done ~11:50): one flight each, `logs/smoke080/run.sh` ->
`logs/smoke080/{ascent,spaceplane,airplane,propPitch,booster}.txt` (ksp0-4; booster = qs_finbooster4; spaceplane =
qs_shuttle2_rigoff). On its end: read each result and its LOG; look for RPC errors / AttributeError / a missing
`rpc per tick` line; compare with recent results (one flight is only a "works" check). Fix breaks, re-fly.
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
