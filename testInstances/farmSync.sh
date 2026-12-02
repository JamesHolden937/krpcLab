#!/usr/bin/env bash
# farmSync.sh [--check] [--force] -- keep ~/kspfarm on the same KSP Retooled build as the live game.
#
# The live game updates itself when `ksp` launches it (~/.local/bin/ksp-retooled-update). The farm is a stripped
# copy of it, so it stayed on whatever rc it was built from (rc11 vs live rc21 on 2026-11-20). This brings it along:
#   1. runs ksp-retooled-update on the live game (KSP_NO_UPDATE=1 skips; offline / game running: carries on);
#   2. compares the live game's buildID64.txt "Branch:" with base/'s;
#   3. if they differ (or --force), and no farm instance is running, rebuilds base/ (mkbase.sh; the old one goes to
#      $KSPFARM/.prev/<oldver>/), the launcher mod, then every instance made by `kspfarm create` whose source has a
#      newer build (`kspfarm rebuild --outdated`: krpcLab ksp0-6 from base/, KSP-UI uix0/viz0, minisystem mini0; their
#      recipes are testInstances/ksp.toml, ~/KSP-UI/tools/farm/*.toml, ~/minisystem/tools/farm/mini0.toml). The
#      instances' old folders go to $KSPFARM/.prev/kspfarm/<name> (one generation); wine prefixes and ports stay.
# --check: only steps 1-2 (exit 0 same, 10 differs).
#
# Run by farmlaunch before every kspfarm batch (~/.config/farmlaunch/kspfarm.pre -> this file), with the farm
# lock held and before the batch's start deadline starts. By hand it takes the farm lock itself.
# Exit 0: in sync (or rebuilt). 1: rebuild failed (message says what is where). 75: farm lock held. 3: farm running.
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
KSPFARM="${KSPFARM:-$HOME/kspfarm}"
LIVE="${KSP_SRC:-$HOME/KSP-Retooled}"
log() { echo "[farmSync] $(date +%H:%M:%S) $*"; }
ver() { sed -n 's/^Branch: *//p' "$1/buildID64.txt" 2>/dev/null | tr -d '\r'; }
CHECK=0; FORCE=0
for a in "$@"; do case "$a" in --check) CHECK=1 ;; --force) FORCE=1 ;; *) echo "usage: farmSync.sh [--check] [--force]" >&2; exit 2 ;; esac; done

# The farm lock: farmlaunch holds it when it runs this as its hook (FARMLAUNCH_HOOK=1); otherwise take it.
if [ -z "${FARMLAUNCH_HOOK:-}" ] && [ -z "${FARMLAUNCH:-}" ]; then
  exec 8>>"${XDG_RUNTIME_DIR:-/tmp}/farmlaunch-kspfarm.lock"
  flock -n 8 || { log "farm lock held: $(cat "${XDG_RUNTIME_DIR:-/tmp}/farmlaunch-kspfarm.lock")"; exit 75; }
fi

if [ "${KSP_NO_UPDATE:-0}" != 1 ]; then
  "$HOME/.local/bin/ksp-retooled-update" || log "live update exited $? (offline, game running, or failed); comparing with the live game as it is"
fi
live=$(ver "$LIVE"); farm=$(ver "$KSPFARM/base")
[ -n "$live" ] || { log "no version in $LIVE/buildID64.txt"; exit 1; }
main_stale=0; [ "$live" = "$farm" ] && [ $FORCE = 0 ] || main_stale=1
# instances whose source (base/, or the live game) has another build than they have
inst_stale=0; "$HOME/.local/bin/kspfarm" rebuild --check >/dev/null 2>&1 || inst_stale=1
if [ $FORCE = 1 ]; then inst_stale=1; fi
if [ $main_stale = 0 ] && [ $inst_stale = 0 ]; then log "farm in sync with the live game ($live)"; exit 0; fi
[ $main_stale = 0 ] || log "farm is ${farm:-missing}, live game is $live"
[ $inst_stale = 0 ] || log "instances behind their source: $("$HOME/.local/bin/kspfarm" rebuild --check | tr '\n' ';')"
[ $CHECK = 1 ] && exit 10

# Never move an instance out from under a running game (any KSP_x64.exe that is not the live game's).
if "$HOME/.local/bin/pgrepf" -a 'KSP_x64\.exe' | grep -v 'KSP-Retooled'; then
  log "farm instances are running (above): not rebuilding; stop them and run again"; exit 3
fi

# Hold the live updater's lock while copying, so a `ksp` launch can't repatch the live game mid-copy.
exec 9>"$HOME/.local/share/ksp-retooled/update.lock"
flock -w 900 9 || { log "live game update still running after 15 min"; exit 1; }
live=$(ver "$LIVE")

t0=$(date +%s)
if [ $main_stale = 1 ]; then
  PREV="$KSPFARM/.prev"; OLD="$PREV/${farm:-unknown}"
  log "rebuilding base ${farm:-} -> $live; old base -> $OLD"
  # one generation of whole-farm backups; the instances' own (.prev/kspfarm) are kept by kspfarm
  find "$PREV" -mindepth 1 -maxdepth 1 ! -name kspfarm -exec rm -rf {} +; mkdir -p "$OLD"
  fail() { log "FAILED: $*. The old base is in $OLD (move it back to restore it)."; exit 1; }
  [ -d "$KSPFARM/base" ] && mv "$KSPFARM/base" "$OLD/base"
  "$HERE/mkbase.sh" >/dev/null || fail "mkbase.sh"
  # saves/default's own files (persistent.sfs, AddOns) came from the live game, which may no longer have that save.
  if [ -d "$OLD/base/saves/default" ] && [ ! -d "$KSPFARM/base/saves/default" ]; then
    cp -a "$OLD/base/saves/default" "$KSPFARM/base/saves/default"
  fi
  log "base built ($(ver "$KSPFARM/base"))"
  "$HERE/../launcherMod/build.sh" >/dev/null || fail "launcherMod/build.sh"
fi
# Every instance with a recipe (or just the stale ones); a failure leaves that instance as it was.
if [ $FORCE = 1 ]; then names=$("$HOME/.local/bin/kspfarm" list --all --json | python3 -c 'import json,sys; print(" ".join(i["name"] for i in json.load(sys.stdin) if i.get("created_by")=="create"))')
  [ -z "$names" ] || "$HOME/.local/bin/kspfarm" rebuild $names || log "WARNING: some instances failed to rebuild (above); they keep their old build"
else
  "$HOME/.local/bin/kspfarm" rebuild --outdated || log "WARNING: some instances failed to rebuild (above); they keep their old build"
fi
log "farm now on $(ver "$KSPFARM/base") in $(( $(date +%s) - t0 )) s; first boot of each instance rebuilds its mod caches (~2 min)"
