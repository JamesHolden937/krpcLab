#!/usr/bin/env bash
# farmSync.sh [--check] [--force] -- keep ~/kspfarm on the same KSP Retooled build as the live game.
#
# The live game updates itself when `ksp` launches it (~/.local/bin/ksp-retooled-update). The farm is a stripped
# copy of it, so it stayed on whatever rc it was built from (rc11 vs live rc21 on 2026-11-20). This brings it along:
#   1. runs ksp-retooled-update on the live game (KSP_NO_UPDATE=1 skips; offline / game running: carries on);
#   2. compares the live game's buildID64.txt "Branch:" with base/'s;
#   3. if they differ (or --force), and no farm instance is running, rebuilds the farm from the live game
#      (KSP-UI's kspui/ is compared by its own instances and rebuilt even when base/ is in sync):
#      base/ (mkbase.sh), the launcher mod, every existing krpclab/ksp<n> (mkclone.sh, prefixes kept),
#      vse/base + vse0 (KSP-VSE mkfarm.sh), minisystem/mini0 if present. The old copies go to $KSPFARM/.prev/
#      (one generation kept; the one before is deleted).
#      kspui/base + uix0 (KSP-UI tools/farm/mkfarm.sh), then viz0 (mkviz.sh) if present; results/ and prefix0 stay.
#      A failed kspui rebuild restores the old copies and does not fail the sync.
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
UI="$KSPFARM/kspui"; UITOOLS="$HOME/KSP-UI/tools/farm"
main_stale=0; [ "$live" = "$farm" ] && [ $FORCE = 0 ] || main_stale=1
ui_stale=0
if [ -x "$UITOOLS/mkfarm.sh" ]; then
  for d in uix0 viz0; do
    [ -d "$UI/$d" ] && { [ $FORCE = 1 ] || [ "$(ver "$UI/$d")" != "$live" ]; } && ui_stale=1
  done
fi
if [ $main_stale = 0 ] && [ $ui_stale = 0 ]; then log "farm in sync with the live game ($live)"; exit 0; fi
[ $main_stale = 0 ] || log "farm is ${farm:-missing}, live game is $live"
[ $ui_stale = 0 ] || log "kspui is behind the live game ($live): uix0 $(ver "$UI/uix0")"
[ $CHECK = 1 ] && exit 10

# Never move an instance out from under a running game (any KSP_x64.exe that is not the live game's).
if "$HOME/.local/bin/pgrepf" -a 'KSP_x64\.exe' | grep -v 'KSP-Retooled'; then
  log "farm instances are running (above): not rebuilding; stop them and run again"; exit 3
fi

# Hold the live updater's lock while copying, so a `ksp` launch can't repatch the live game mid-copy.
exec 9>"$HOME/.local/share/ksp-retooled/update.lock"
flock -w 900 9 || { log "live game update still running after 15 min"; exit 1; }
live=$(ver "$LIVE")

PREV="$KSPFARM/.prev"

# kspui/ (KSP-UI's own lean copy and its full-visuals viz0). Never fails the sync: other projects'
# batches must not be blocked by it.
sync_ui() {
  local old="$PREV/kspui" viz=0 d t0
  t0=$(date +%s)
  [ -d "$UI/viz0" ] && viz=1
  rm -rf "$old"; mkdir -p "$old"
  for d in base uix0 viz0; do [ -d "$UI/$d" ] && mv "$UI/$d" "$old/"; done
  if "$UITOOLS/mkfarm.sh" >/dev/null && { [ $viz = 0 ] || "$UITOOLS/mkviz.sh" >/dev/null; }; then
    log "kspui rebuilt on $(ver "$UI/uix0") in $(( $(date +%s) - t0 )) s; old copies -> $old"
  else
    for d in base uix0 viz0; do [ -d "$old/$d" ] && { rm -rf "$UI/$d"; mv "$old/$d" "$UI/"; }; done
    log "WARNING: kspui rebuild FAILED; the old kspui copies are back, still behind the live game"
  fi
}
if [ $main_stale = 0 ]; then sync_ui; exit 0; fi

t0=$(date +%s)
log "rebuilding the farm ${farm:-} -> $live; old copies -> $PREV/${farm:-unknown}"
rm -rf "$PREV"; mkdir -p "$PREV/${farm:-unknown}/krpclab" "$PREV/${farm:-unknown}/vse" "$PREV/${farm:-unknown}/minisystem"
OLD="$PREV/${farm:-unknown}"
fail() { log "FAILED: $*. The old farm is in $OLD (move it back to restore it)."; exit 1; }

clones=(); for d in "$KSPFARM"/krpclab/ksp[0-9]*; do [ -d "$d" ] && clones+=("${d##*/ksp}"); done
[ -d "$KSPFARM/base" ] && mv "$KSPFARM/base" "$OLD/base"
for n in "${clones[@]}"; do mv "$KSPFARM/krpclab/ksp$n" "$OLD/krpclab/"; done
for d in base vse0 stockMods; do [ -e "$KSPFARM/vse/$d" ] && mv "$KSPFARM/vse/$d" "$OLD/vse/"; done
mini=0; [ -d "$KSPFARM/minisystem/mini0" ] && { mini=1; mv "$KSPFARM/minisystem/mini0" "$OLD/minisystem/"; }

"$HERE/mkbase.sh" >/dev/null || fail "mkbase.sh"
log "base built ($(ver "$KSPFARM/base"))"
for n in "${clones[@]}"; do
  rm -f "$HERE/ksp$n"            # the testInstances/ksp<n> symlink; mkclone makes it again
  "$HERE/mkclone.sh" "$n" >/dev/null || fail "mkclone.sh $n"
  [ -e "$OLD/krpclab/ksp$n/.audio" ] && cp -a "$OLD/krpclab/ksp$n/.audio" "$KSPFARM/krpclab/ksp$n/"
done
log "krpclab clones built: ${clones[*]}"
"$HERE/../launcherMod/build.sh" >/dev/null || fail "launcherMod/build.sh"
if [ -x "$HOME/KSP-VSE/tools/farm/mkfarm.sh" ]; then
  "$HOME/KSP-VSE/tools/farm/mkfarm.sh" >/dev/null || fail "KSP-VSE mkfarm.sh"; log "vse rebuilt"
fi
if [ $mini = 1 ]; then
  "$HOME/minisystem/tools/farm/mkfarm.sh" >/dev/null || fail "minisystem mkfarm.sh"; log "minisystem mini0 rebuilt"
fi
log "farm now on $(ver "$KSPFARM/base") in $(( $(date +%s) - t0 )) s; first boot of each instance rebuilds its mod caches (~2 min)"
if [ $ui_stale = 1 ]; then sync_ui; fi
