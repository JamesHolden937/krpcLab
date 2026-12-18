# HANDOFF -- read this first, rewrite it last

## 2026-12-18: panel TERMINATE + scene-change auto-terminate (common/panel.py, a170530)
- `ControlPanel.terminate_pressed()` now also fires on an unannounced scene change/vessel switch (mod's `epoch` stream), for every pilot, launcher or not; TERMINATE falls back to a direct `panel_read` when the stream dies. Cause of the user's "TERMINATE does nothing" not reproduced (farm down): unverified in game; rebuild bundle + restart script.

## 2026-12-01 later: `mkclone.sh` is gone; `testInstances/ksp.toml` is the recipe
- `kspfarm create ksp<n> --recipe testInstances/ksp.toml --group krpclab --port <50100+2n>`; `kspfarm rebuild ksp0
  ...` after changing base/ or the recipe (`miniSystem.sh` does that itself). Texture stripping: `stripTextures.sh`.
- Verified: six instances fly the October hac save with the same two outcome clusters (`kfrecipe`, LOG18073-78).
  `.stream_port` kept for the old probes. No `persistent.sfs` in `saves/default` any more (flights load fine).
- New mods in base from the live game (ExtraplanetaryLaunchpads, RationalResources*): not stripped; batchHooks will
  call instances "the same game" since all have them.

## 2026-12-01: farm launching moved to the `kspfarm` CLI; KSP-VSE is gone
- Deleted `testInstances/{start,stop,watchdog,kwinRun,spawn,procs}.sh` and the per-clone `run-ksp.sh`. Use
  `kspfarm start ksp{0..5}` / `kspfarm stop --all` / `status` / `logs`. `prune.sh` is each ksp<n>'s pre-start.
- Batch scripts still go through farmlaunch, which now runs beside the caller's own leases (`multirot.sh` restarts
  the farm from inside the batch with kspfarm).
- Lost with the old scripts: watchdog's frozen-clock and VRAM warnings; unlimited relaunch (now 3 per lease).
- Fixed: clones had no `saves/default` after a rebuild (the live game stopped having one) and `syncSaves.sh push`
  skipped them without failing; farmSync then died in minisystem's mkfarm. batchHooks counted Proton wrappers as
  games (36 for 6). VSE steps removed from farmSync (the user: "VSE disappeared, nothing we can do about it").
- Retired-script mentions in older entries and per-pilot handoffs are history.
- Farm smoke batches `kfsmoke` (kspfarm, LOG18043-66) and `abold` (old scripts, LOG18067-72), `qs_s2_hac0` only:
  not measurements. That save predates MiniSystem and misses ~480 km. batchHooks counted them: its "AUDIT DUE"
  (batch 15) printed after `abold` and the audit has NOT been done.
- Farm rebuilt on Retooled 1.13.0-rc34.


**Split per pilot (2026-11-18, to cut tokens):** this file holds only what every session needs. Each pilot's
state is in `docs/<pilot>/handoff.md`: read the one for the pilot you will work on, and **write that pilot's
section there, not here.** Only cross-pilot items go here.

| pilot | file | last worked | where it stands / next |
|---|---|---|---|
| boosterland | docs/boosterland/handoff.md | 2026-11-18 22:00 | plan, not started: flip throttle u=max(0,(q*max(M/q)-Tc)/G) at boostback end; first fix gimbal read as 0 (locked); farm down |
| ascent | docs/ascent/handoff.md | 2026-11-28 | 0.8.0 smoke reached orbit (LOG18029); in-flight saves broken by new MiniSystem |
| recon | docs/recon/handoff.md | 2026-11-18 | QUDRAC flies the mission; blocker: nose slam at main-gear contact; not pushed |
| airplane | docs/airplane/handoff.md | 2026-11-08 | crash guard deleted; screening batch to re-fly on 4 instances; not pushed |
| propPitch | docs/propPitch/handoff.md | 2026-12-17 | stacked-motor model fix, unflown; next: clamp bench (benchRig.py) |
| spaceplane | docs/spaceplane/handoff.md | 2026-11-01 | APPROACH_BEST_LD deleted; next: fly heavy-1101 |
| tooling | docs/handoffTooling.md | 2026-11-28 | kRPC 0.8.0 smoke done, kspSim port merged; new MiniSystem on farm; WaypointManager crashed farm flight loads (stripped); kspSim port on branch kspSim080 |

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

**kspSim port merged (443b31c); 862 tests pass on PyPy and CPython** (fixed one test sample: uint32 got 2^40).

**Next, in order:**
1. **Ask the user (open):** pin the farm to the old MiniSystem F=0.2 (`~/minisystem/backups/` has older patches;
   farmSync copies the live game's `GameData/MiniSystem`, so a pin needs an override there), or adopt F=0.0237 and
   remake the in-flight reference saves. Booster work waits on it (re-fly qs_fin2live1118 against cap1118b after).
2. One kspSim flight, not yet flown: `detachjob start simsmoke -- farmlaunch -- ./kspSim/tools/simfly.sh qs_shuttle2 1 1`
   (farm down; the model predates the new MiniSystem, so this only checks the 0.8 protocol).
   `logs/kspsim-missing.txt` lists RPCs the sim lacks; port or delete `kspSim/tools/krpcproxy.py` (0.7 wire);
   `tools/services.py --json` lacks the `internal` flag; `kspSim/attitude.py` still models 0.7's autopilot;
   kspSim/CLAUDE.md still says "Broken since 2026-11-14" and names fastclient / 0.7.
3. `git worktree remove .wt-sim`; update CLAUDE.md's MiniSystem banner after step 1; docs/airplane: the upset at
   engage (rotor 25/213 rpm, LOG18026/18032; 11-06 flights read ~70 rpm, spd 155 v 117) is unexplained.
4. Tell the user: live game's START SCRIPT / panel under the release unexercised; `~/.cache/bazel` (17 GB),
   `~/bazelisk`, `.krpc070/` no longer needed (theirs to delete); WaypointManager may crash the live game too
   (only seen on the stripped farm copy). The 11:15 relay task never sent its message (its session stalled at
   send_message, probably a permission prompt); `batchHooks` notify-send times out.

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
