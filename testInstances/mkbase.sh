#!/usr/bin/env bash
#
# mkbase.sh -- build testInstances/base, a stripped copy of the live KSP
# install for unattended measurement flights.
#
# The live install is only ever READ.  Everything is written under
# testInstances/.  Graphics mods listed in strip.txt are never copied, so
# this is a ~7 GB copy rather than a 14 GB one.  Plugins are compiled against
# $KSPFARM/stockref (stock 1.12.5 assemblies; see below).
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${KSP_SRC:-$HOME/KSP-Retooled}"
# Built into the shared farm (~/kspfarm, see its README.md); testInstances/base
# is a symlink to it so every script and tool keeps finding it here.
KSPFARM="${KSPFARM:-$HOME/kspfarm}"
BASE="$KSPFARM/base"

[ -f "$SRC/KSP_x64.exe" ] || { echo "no KSP at: $SRC" >&2; exit 1; }
command -v tar >/dev/null || { echo "tar required" >&2; exit 1; }

if [ -e "$BASE" ]; then
  echo "base/ already exists -- remove it first if you mean to rebuild:"
  echo "  rm -rf '$BASE'"
  exit 1
fi

# The live game and the farm are KSP Retooled (Unity 6.7) since 2026-11-13 (the farm since that evening), so base/
# is a stripped copy of the live install as it is. Mods are still compiled against stock 1.12.5 (mcs cannot target
# Retooled's netstandard 2.1 assemblies, and 1.12-built mods run on Retooled): $KSPFARM/stockref is a stock
# 1.12.5 copy kept only for its assemblies, never launched. Missing, it is made from a reflink copy of the live
# install reverted to stock (a Retooled install keeps the stock files it replaced in .retooled/original).
STOCKREF="$KSPFARM/stockref"
if [ ! -f "$STOCKREF/KSP_x64_Data/Managed/Assembly-CSharp.dll" ]; then
  [ -f "$SRC/.retooled/journal.json" ] || { echo "no $STOCKREF and $SRC is not a Retooled install to revert" >&2; exit 1; }
  RP_DIR="$HOME/.local/share/ksp-retooled/cli/$(cat "$HOME/.local/share/ksp-retooled/cli/current")"
  rm -rf "$STOCKREF.tmp"
  echo "making $STOCKREF: reflink copy of $SRC reverted to stock 1.12.5"
  cp -a --reflink=always "$SRC" "$STOCKREF.tmp"
  "$HOME/.dotnet/dotnet" "$RP_DIR/retooled-patch.dll" revert --install "$STOCKREF.tmp"
  rm -rf "$STOCKREF.tmp/.retooled" "$STOCKREF.tmp/Launcher_Data"
  mv "$STOCKREF.tmp" "$STOCKREF"
fi
REFM="$STOCKREF/KSP_x64_Data/Managed"

echo "source : $SRC"
echo "base   : $BASE"

# --- what never gets copied -----------------------------------------------
# tar matches these against archive member names, which start "./".
EX=()
while read -r m; do
  case "$m" in ''|\#*) continue ;; esac
  EX+=( --exclude="./GameData/$m" )
done < "$HERE/strip.txt"
EX+=( --exclude="./GameData/Blackrack_TUFX.cfg" )   # the TUFX profile, orphaned

# Regenerable caches: leaving them would make KSP trust a part database built
# against a different GameData.  Deleting them costs one slow first boot.
EX+=( --exclude="./GameData/ModuleManager.ConfigCache"
      --exclude="./GameData/ModuleManager.ConfigSHA"
      --exclude="./GameData/ModuleManager.Physics"
      --exclude="./GameData/ModuleManager.TechTree"
      --exclude="./PartDatabase.cfg" )

# Bulk we do not need, and the previous session's own output.
EX+=( --exclude="./Screenshots" --exclude="./thumbs" --exclude="./Replays"
      --exclude="./Logs" --exclude="./KSP.log" --exclude="./CKAN"
      --exclude="./DisabledMods" --exclude="./saves/*/Backup" )
# Retooled's own stock backup and launcher donor files, the live game's load caches (KSPLoadFixes and KOE are
# stripped), Retooled's regenerable texture cache, and the pre-Retooled saves.
EX+=( --exclude="./.retooled" --exclude="./Launcher_Data" --exclude="./KSPLoadFixes-cache"
      --exclude="./KerbalOverEngineering-cache" --exclude="./PluginData/TextureCache"
      --exclude="./saves-stock-1.12.5" --exclude="./HANDOFF.md" )

# --- second round: texture data inside mods that STAY (1.2 GB) ------------
# Nothing here is a part model or a part .cfg.  KSP derives a part's drag cube
# from its MESH, so dropping the surface textures of a kept mod leaves mass and
# drag area untouched -- verified: identical 27.25 t separation mass and `cda`
# within 1% of an unstripped instance from the same quicksave.  It costs ~1400
# `Texture '...' not found` lines per load, which is what those are.
# See keepNotes.md, "Removed, second round".
#
# ReStock: the .mu meshes stay; only the surface textures and the engine-plume
# models go.  Its DRAG_CUBE / @mass patches are what keep the vehicle the same
# vehicle, and they are in Patches/, not here.
EX+=( --exclude="./GameData/ReStock/Assets/*/*.dds"
      --exclude="./GameData/ReStock/FX" )
# Squad/SquadExpansion: agency logos, IVA interiors (flown uncrewed), stock
# plume models, tutorials, mission content, stock craft.  No part touched.
EX+=( --exclude="./GameData/Squad/Agencies"
      --exclude="./GameData/Squad/Spaces"
      --exclude="./GameData/Squad/Tutorials"
      --exclude="./GameData/Squad/FX/*.mu"
      --exclude="./GameData/SquadExpansion/*/Banners"
      --exclude="./GameData/SquadExpansion/*/Missions"
      --exclude="./GameData/SquadExpansion/*/Ships" )
# The regenerable half of the KSPCF cache.  Its SIBLINGS -- the answered
# first-run prompts in the same PluginData directory -- must NOT be excluded;
# deleting those is the silent loading-screen hang documented below.
EX+=( --exclude="./GameData/KSPCommunityFixes/PluginData/TextureCache" )

mkdir -p "$BASE"
[ -L "$HERE/base" ] || ln -s "$BASE" "$HERE/base"
tar -C "$SRC" -cf - "${EX[@]}" . | tar -C "$BASE" -xf -

# --- mod-local caches -----------------------------------------------------
# GameData/*/PluginData is deliberately COPIED, not wiped.  It holds the
# answers to mods' first-run prompts, and KSPCommunityFixes asks about its
# loading optimisations (Making History parts, IVA, the PNG texture cache)
# with a modal dialog *during the loading screen*.  With those answers gone
# the loader sits on a dialog that an unattended, 640x360, off-screen
# instance can never click -- which looks exactly like a hang at
# "Preloading Asset Bundle Definitions", and cost most of a session to find.
# The regenerable part (KSPCommunityFixes/PluginData/TextureCache) is NOT
# copied any more -- the second-round strip deleted most of the textures it
# cached, so it would be a cache of files that are gone.  It rebuilds itself;
# the stripped base still reaches kRPC in 39 s.

# --- the auto-load plugin -------------------------------------------------
# kRPC stops its servers outside a game scene, and the main menu is one, so an
# unattended instance has to load a save by itself before anything can connect.
# See README.md, "Why there is a plugin in here".
# The farm runs the MiniSystem planet patch (a MODIFIED Kerbol system; see miniSystem.sh).
MINI="${MINISYSTEM:-$HOME/minisystem}/GameData/MiniSystem"
if [ -f "$MINI/MiniSystem.cfg" ]; then
  rm -rf "$BASE/GameData/MiniSystem"; cp -a "$MINI" "$BASE/GameData/MiniSystem"; echo "MiniSystem installed (modified Kerbol system)"
else
  echo "WARNING: no $MINI -- base/ will run the stock system, unlike the rest of the farm" >&2
fi
rm -rf "$BASE/GameData/Kopernicus/Cache"/*
if [ -f "$HERE/autoloadSrc/AutoLoadSave.cs" ]; then
  M="$REFM"
  if command -v mcs >/dev/null; then
    mcs -target:library -out:"$HERE/autoloadSrc/BoosterlandAutoLoad.dll" \
        -r:"$M/Assembly-CSharp.dll" -r:"$M/UnityEngine.dll" \
        -r:"$M/UnityEngine.CoreModule.dll" \
        "$HERE/autoloadSrc/AutoLoadSave.cs" || {
          echo "plugin build failed" >&2; exit 1; }
  fi
  if [ -f "$HERE/autoloadSrc/BoosterlandAutoLoad.dll" ]; then
    D="$BASE/GameData/BoosterlandAutoLoad"
    mkdir -p "$D"
    cp -f "$HERE/autoloadSrc/BoosterlandAutoLoad.dll" "$D/"
    cp -f "$HERE/autoloadSrc/autoload.cfg" "$D/"
    echo "auto-load plugin installed"
  else
    echo "WARNING: no mcs (mono) to build BoosterlandAutoLoad.dll -- instances will" >&2
    echo "         sit at the main menu and never open their kRPC port." >&2
  fi
fi

# --- the time-scale plugin ------------------------------------------------
# Runs a flight faster than real time WITHOUT touching Time.fixedDeltaTime, so
# every physics step is the step the vehicle flies at 1x.  KSP's own physics
# warp does the opposite -- it multiplies fixedDeltaTime to hold CPU cost flat,
# which is an integration-fidelity loss exactly where this vehicle lives.
# Off by default; ../tools/timescale.py turns it on per instance.  See
# keepNotes.md, "Flying faster than real time".
if [ -f "$HERE/timescaleSrc/TimeScale.cs" ]; then
  M="$REFM"
  if command -v mcs >/dev/null; then
    mcs -target:library -out:"$HERE/timescaleSrc/BoosterlandTimeScale.dll" \
        -r:"$M/Assembly-CSharp.dll" -r:"$M/UnityEngine.dll" \
        -r:"$M/UnityEngine.CoreModule.dll" \
        "$HERE/timescaleSrc/TimeScale.cs" || {
          echo "timescale plugin build failed" >&2; exit 1; }
  fi
  if [ -f "$HERE/timescaleSrc/BoosterlandTimeScale.dll" ]; then
    D="$BASE/GameData/BoosterlandTimeScale"
    mkdir -p "$D"
    cp -f "$HERE/timescaleSrc/BoosterlandTimeScale.dll" "$D/"
    # The control file lives at the instance root, not in GameData: it is
    # per-instance state, and `kspfarm create` gives each clone its own copy of
    # everything writable there.
    printf 'mode = off\nscale = 1.0\nmax_scale = 8.0\nquant_s = 0.05\n' \
        > "$BASE/timescale.txt"
    echo "time-scale plugin installed (off by default)"
  fi
fi

# --- the collision instrument ---------------------------------------------
# Logs every collision and joint break of the active vessel to KSP.log as
# "[CollisionSpy] ...".  Built from source like the two above.
if [ -f "$HERE/collisionSpySrc/CollisionSpy.cs" ] && command -v mcs >/dev/null; then
  M="$REFM"
  D="$BASE/GameData/CollisionSpy"
  mkdir -p "$D"
  mcs -target:library -out:"$D/CollisionSpy.dll" \
      -r:"$M/Assembly-CSharp.dll" -r:"$M/UnityEngine.dll" \
      -r:"$M/UnityEngine.CoreModule.dll" -r:"$M/UnityEngine.PhysicsModule.dll" \
      -r:"$M/UnityEngine.UI.dll" \
      "$HERE/collisionSpySrc/CollisionSpy.cs" || {
        echo "CollisionSpy build failed" >&2; exit 1; }
  echo "CollisionSpy installed"
fi

# --- the drain-valve selector ---------------------------------------------
# A release valve drains only the resources ticked in its part menu, and kRPC
# cannot reach those ticks; this adds an event it can ("Release propellant").
# The spaceplane triggers it at startup on any valve with nothing ticked.
if [ -f "$HERE/drainSelectSrc/DrainSelect.cs" ] && command -v mcs >/dev/null; then
  M="$REFM"
  D="$BASE/GameData/DrainSelect"
  mkdir -p "$D"
  mcs -target:library -out:"$D/DrainSelect.dll" \
      -r:"$M/Assembly-CSharp.dll" -r:"$M/UnityEngine.dll" \
      -r:"$M/UnityEngine.CoreModule.dll" -r:"$M/UnityEngine.UI.dll" \
      "$HERE/drainSelectSrc/DrainSelect.cs" || {
        echo "DrainSelect build failed" >&2; exit 1; }
  cp -f "$HERE/drainSelectSrc/DrainSelect.cfg" "$D/"
  echo "DrainSelect installed"
fi

# --- frame rate: vsync off, and only as many frames as the speedup needs ---
# SYNC_VBL pins the instance to the virtual output's 60 Hz, and that pins the
# achievable time scale: Unity applies control input once a frame, so the
# autopilot's commands land on a grid of `timeScale / fps`.  At 60 fps and a
# 0.05 s quantum the ceiling is 3x; with vsync off and 90 fps it is 4.2x.
#
# **More frames is not better.**  Measured on the booster: 196 fps reached
# 3.38x and 89 fps reached 4.22x in the same wall-clock time, because
# rendering and physics share the one main thread and KSP's physics is
# single-threaded.  The optimum is the LOWEST frame rate that still meets the
# quantum, `fps ~= target_speed / quant_s`, not the highest the machine can
# draw.  Nothing reads these pixels.
sed -i 's/^SYNC_VBL = .*/SYNC_VBL = 0/; s/^FRAMERATE_LIMIT = .*/FRAMERATE_LIMIT = 90/' \
    "$BASE/settings.cfg"

# --- kRPC: start the server without being asked ---------------------------
K="$BASE/GameData/kRPC/PluginData/settings.cfg"
sed -i 's/^\(\s*autoStartServers\s*=\s*\).*/\1True/' "$K"
grep -q "autoStartServers = True" "$K" || { echo "kRPC autostart not set" >&2; exit 1; }

# --- MechJeb: no per-craft settings from the live game ---------------------
# ascent/ sets every MechJeb field it relies on over kRPC; whatever the user
# last configured live for a craft type must not ride along into the farm.
rm -f "$BASE"/GameData/MechJeb2/Plugins/PluginData/MechJeb2/*.cfg
[ -f "$BASE/GameData/kRPC/KRPC.MechJeb.dll" ] || echo "warning: no KRPC.MechJeb in kRPC/ -- ascent/ cannot fly" >&2

# --- graphics settings: small window, cheap frame, physics untouched -------
S="$BASE/settings.cfg"
set_key() { sed -i "s/^\(\s*$1\s*=\s*\).*/\1$2/" "$S"; }
# Kept in step with the instances' kspfarm resolution, though the command line it passes wins
# over these: an instance started some other way should still come up small.
set_key SCREEN_RESOLUTION_WIDTH   160
set_key SCREEN_RESOLUTION_HEIGHT  100
set_key FULLSCREEN                False
set_key QUALITY_PRESET            0
set_key ANTI_ALIASING             0
# **VRAM is the constraint, and it was measured rather than assumed.**  This
# line used to read "dropping it only saves VRAM, which is not the constraint
# on a 16 GB card".  Four instances at full-res textures were measured at
# 4673 + 4685 + 2879 + 2659 MiB -- 14.9 GB of a 16.3 GB card, leaving ~700 MB
# for the whole desktop.  That is not a comfort problem: an exhausted card
# loses GL contexts, and a lost context takes down *every* GL client at once,
# which is the "all four instances died together" entry in
# docs/testInstances.md and the browser core dump that was mistaken for its
# cause.  The desktop going glitchy whenever the farm runs is the same
# shortage seen from the other side.
#
# Quarter-res costs nothing that is measured here.  Nothing in this project
# reads a pixel: the flight software works from kRPC telemetry and
# simulate_aerodynamic_force_at, and texture resolution is a load-time mipmap
# choice that touches no mesh, no DRAG_CUBE and no mass -- which is the thing
# ReStock is kept for.  It does invalidate the KSPCommunityFixes PNG cache,
# so the first boot after changing it rebuilds ~370 MB per instance, once.
set_key TEXTURE_QUALITY           "${TEXTURE_QUALITY:-3}"
set_key SHADOWS_QUALITY           0
set_key LIGHT_QUALITY             0
# Render-only, like the lines above: none touches a collider, a PQS mesh (the
# TERRAIN preset at the bottom of settings.cfg is separate and stays High, as
# in the live game: its maxSubdivision sets the PQS quads the ground colliders
# are built from, so lowering it changes touchdowns, wheel contact and
# terrain height under the vessel), a part module's physics
# or kRPC's telemetry.  SURFACE_FX is engine-exhaust dust; the highlights are
# mouse-over part outlines; reflection probes only feed shaders.
set_key TERRAIN_SHADER_QUALITY    0
set_key REFLECTION_PROBE_REFRESH_MODE 0
set_key REFLECTION_PROBE_TEXTURE_RESOLUTION 0
set_key SURFACE_FX                False
set_key HIGHLIGHT_FX              False
set_key INFLIGHT_HIGHLIGHT        False
set_key COMET_SHOW_GEYSERS        False
set_key COMET_SHOW_NEAR_DUST      False
set_key FLT_VESSEL_LABELS         False
set_key KERBNET_BACKGROUND_FLUFF  False
# Not graphics, and none feeds physics or kRPC (nothing in this repo reads
# stock delta-v, persistent.sfs or the update check).  Measured neutral on
# results and on CPU per physics step (2026-11-11, ksp0-3 A/B); kept because
# each removes main-thread or disk work a long batch would otherwise do:
# delta-v stage simulation, a whole-save autosave every 5 min plus 5 backups,
# temperature gauges, a network call at boot.  Sound is off in kspfarm.
set_key DELTAV_CALCULATIONS_ENABLED False
set_key DELTAV_APP_ENABLED        False
set_key AUTOSAVE_INTERVAL         100000000
set_key AUTOSAVE_SHORT_INTERVAL   100000000
set_key SAVE_BACKUPS              0
set_key TEMPERATURE_GAUGES_MODE   0
set_key CHECK_FOR_UPDATES         False
set_key CELESTIAL_BODIES_CAST_SHADOWS False
set_key PLANET_SCATTER            False
set_key PLANET_SCATTER_FACTOR     0
# 60 fps is a cap, not a target.  KSP runs at most
# PHYSICS_FRAME_DT_LIMIT / fixedDeltaTime = 0.04 / 0.02 = 2 physics steps per
# rendered frame, so real-time physics needs >= 25 fps.  60 leaves 2.4x
# headroom and stops the GPU rendering hundreds of frames nobody looks at.
# PHYSICS_FRAME_DT_LIMIT itself is NOT touched: it sets the timestep.
set_key FRAMERATE_LIMIT           60

echo
echo "base built: $(du -sh "$BASE" | cut -f1)"
echo "  GameData: $(du -sh "$BASE/GameData" | cut -f1)  ($(ls "$BASE/GameData" | wc -l) entries)"
echo "next: kspfarm create ksp<n> --recipe ksp.toml --group krpclab --port <50100+2n> (see ksp.toml)"
