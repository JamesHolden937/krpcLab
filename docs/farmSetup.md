# Setting up the measurement farm

**Where the game copies live:** in the shared farm `~/kspfarm`. Read `~/kspfarm/README.md` first.
- `base/` is `~/kspfarm/base`, and the instances `ksp<n>` and `prefix<n>` are in `~/kspfarm/krpclab/`.
- `testInstances/{base,ksp<n>,prefix<n>}` are symlinks to them, so every path in this repo still
  works. `mkbase.sh` and the `ksp.toml` recipe's last step create the real directories there plus the links.
  `KSPFARM=<dir>` moves the farm.
- Other projects' instances may share the farm (`~/kspfarm/<project>/`). Never run them while
  these are up.

The farm is a set of headless copies of Kerbal Space Program, each with its
own kRPC port, that the harnesses fly unattended and in parallel. **The game
copies are not in this repository and never will be**: KSP is commercial
software, so you build them from your own install. This page covers going
from a clean checkout to six instances. To find out why the farm is built this
way, read [testInstances.md](testInstances.md),
[`testInstances/README.md`](../testInstances/README.md) and
[`testInstances/keepNotes.md`](../testInstances/keepNotes.md).

You don't need the farm for the offline tests (`python3 -m unittest`) or for
flying a single autopilot against the game you already play
(`./run.sh --pilot spaceplane`). You need it for the farm harnesses
(`quickglide.py`, `savefly.sh`, rotations) and for probing new `kspSim`
models.

## What you need

**A legal KSP install.** Since 2026-11-13 the farm is built from KSP **Retooled 1.13** (Unity 6.7; the
live game, `~/KSP-Retooled`), the Windows build (`KSP_x64.exe`), run under Proton. Before that it was
stock 1.12.x, and those results are not comparable. Set `KSP_SRC=/path` to point somewhere else. The install
is only ever read. Plugins compile against `~/kspfarm/stockref` (stock 1.12.5 assemblies), which `mkbase.sh`
makes from a reflink copy of the install reverted to stock (`.retooled/original`) if it is missing.

**The mods in it.** These are the mods the reference saves were flown with.
**AtmosphereAutopilot was removed on 2026-10-21** (farm and live): its
`SyncModuleControlSurface` moves an overridden surface at 2 x |command| /s
and freezes it at 0, so small deflections were unreachable.  The reference
saves were renamed to stock `ModuleControlSurface` -- without that, every
surface loads at authority limiter 100 instead of the saved 150.
The craft depend on them for mass, drag and control-surface behaviour, so
leaving one out gives you a different vehicle (see the trap below). Get them
from CKAN or from each mod's own release page:

| mod | version | why |
|---|---|---|
| kRPC | **0.7.0** | the server. `requirements.txt` pins the client to match |
| ModuleManager | 4.2.3 | |
| ReStock | 1.5.1 | rewrites mesh, drag cube and mass on most stock parts. **Not cosmetic** |
| PersistentThrust (+ Navigator) | 1.7.5 | replaces the engine PartModule |
| FullAutoStrut | | adds struts to the vessel |
| AxisGroupController | | |
| B9PartSwitch | 2.21.0 | |
| Kopernicus, ModularFlightIntegrator | 1.12.1.247, 1.2.10 | |
| KSPCommunityFixes, Harmony, KSPBurst, BurstPQS, Shabby, ClickThroughBlocker, ToolbarControl | 1.41.1, 2.2.1, 1.7.4, 0.1.24, 0.4.2.0, 2.1.10, 0.1.9 | dependencies |

You can have any other mods installed. `mkbase.sh` leaves out every directory
listed in [`testInstances/strip.txt`](../testInstances/strip.txt) (visual,
audio and UI mods). A mod that is in neither list gets copied, and if it
touches the vessel it changes the measurement.

**Tools.** The farm was developed on Linux (KDE/Wayland, 16 cores, 30 GB RAM
plus zram). You need:

- [`umu-run`](https://github.com/Open-Wine-Components/umu-launcher) and a
  GE-Proton in `~/.steam/root/compatibilitytools.d/` (the newest one is used)
- `kwin_wayland`, which gives each instance its own invisible
  `--virtual` compositor. `kspfarm` (`~/kspfarm-cli`) does the launching
- `mcs` (Mono) to build the two farm plugins, `tar`, `ss`, `systemd-inhibit`
- Python 3 with a venv. `./run.sh` creates `.venv` on first use. PyPy is
  optional but about 7x faster for the test suite:
  `kspSim/tools/pypysetup.sh`

**Disk and memory.** `base/` is about 7.5 GB. Each clone is a hardlink farm of
about 10 MB plus its own 1.3 GB wine prefix. Each running instance uses about
4 GB of RAM. Six instances is the tested maximum; a seventh saturated the CPU
at boot.

**A wine prefix to copy (optional).** `kspfarm create` copies
`~/.local/share/ksp-prefix` (or `KSP_PREFIX=`) when it exists. Otherwise umu
builds a fresh prefix on first launch, which is slower.

## Build it

`./setup.sh` at the root does all of this: it asks for your install's path
and the instance count, checks the tools below, then runs the same steps.
By hand:

```bash
cd testInstances
./mkbase.sh                 # base/ from your install: stripped, kRPC autostart,
                            # ports, and the two plugins built with mcs
for n in 0 1 2 3 4 5; do kspfarm create ksp$n --recipe ksp.toml --group krpclab --port $((50100 + 2 * n)); done
./syncSaves.sh push         # copy saves/ into every instance
./syncSaves.sh check        # ... and confirm it
```

`mkbase.sh` installs two small plugins, both from source in this repository:

- `autoloadSrc/` loads a quicksave from the main menu. kRPC deliberately does
  not listen while the game is at the menu, so an unattended instance would
  otherwise never open its port.
- `timescaleSrc/` sets the physics time scale from a file that the
  harness writes (`common/timescale.py`, `tools/timescale.py`).

The `.dll` files are not tracked: `mkbase.sh` builds all three (the two
above and `collisionSpySrc/`) with `mcs` (mono) against your own
`base/KSP_x64_Data/Managed/`, so install mono first.

## Run it

```bash
./nosleep.sh start          # a suspend mid-batch reads as a crash
kspfarm start ksp{0..5}     # returns when every port is up; restarts crashed games
...                         # fly: see spaceplane/CLAUDE.md, boosterland/CLAUDE.md
kspfarm stop --all
./nosleep.sh stop
```

Instance N listens on rpc `50100 + 2N` and stream `50101 + 2N`, which leaves
the normal install's 50000/50001 free to play on. The first boot of a fresh
clone is slow: it compiles its shader caches, and the log goes quiet for a
minute or two. That is not a hang (`keepNotes.md` has the one that is).

## Check it before you trust it

- `diff -r testInstances/ksp0/GameData testInstances/base/GameData` should
  show nothing but per-instance config. Instances that drifted apart in mod
  set once cost a whole session.
- `testInstances/actuators.py` on a craft before any other work with it.
- `swapon --show` should be near zero before and after a batch. Restart the
  farm between sessions: hours of flying bias the results.
- `pgrepf -a spaceplane.autopilot` should show one process per busy instance
  and none once the batch is over.
