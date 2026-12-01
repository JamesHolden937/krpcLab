#!/usr/bin/env bash
#
# mkclone.sh <n> -- make instance ksp<n> and its wine prefix, and register it with kspfarm (which launches it).
#
# The clone is hardlinked against base/, then every file KSP might rewrite in
# place has its link broken back into a private copy.  A clone therefore costs
# about 10 MB of disk instead of 7.5 GB.  base/ is never run, so nothing
# writes to the shared inodes.
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# The game copies live in the shared farm, ~/kspfarm (see its README.md):
# base in $KSPFARM/base, this project's clones and prefixes in
# $KSPFARM/krpclab.  testInstances/ksp<n>, prefix<n> and base are symlinks to
# them, so every other script and tool keeps addressing testInstances/.
KSPFARM="${KSPFARM:-$HOME/kspfarm}"
BASE="$KSPFARM/base"
N="${1:?usage: mkclone.sh <n>}"
DIR="$HERE/ksp$N"
PREFIX="$HERE/prefix$N"
REALDIR="$KSPFARM/krpclab/ksp$N"
REALPREFIX="$KSPFARM/krpclab/prefix$N"
SRCPREFIX="${KSP_PREFIX:-$HOME/.local/share/ksp-prefix}"

# Ports start at 50100 so a clone never collides with the normal install's
# 50000/50001 -- you can play while these fly.
RPC=$((50100 + 2 * N))
STREAM=$((50101 + 2 * N))

[ -d "$BASE" ] || { echo "no base/ -- run ./mkbase.sh first" >&2; exit 1; }
[ -e "$DIR" ] || [ -e "$REALDIR" ] && { echo "ksp$N already exists" >&2; exit 1; }

echo "clone  : $DIR"
echo "ports  : rpc $RPC  stream $STREAM"

mkdir -p "$KSPFARM/krpclab"
cp -al "$BASE" "$REALDIR"
ln -s "$REALDIR" "$DIR"

# --- break the links on everything writable -------------------------------
# cp -al hardlinks files but recreates directories, so a NEW file in a clone
# is already private.  Only pre-existing files are shared, and these are the
# ones KSP or a mod rewrites.
unshare() {                       # replace a hardlink with a private copy
  [ -f "$1" ] || return 0
  cp -a --remove-destination "$1" "$1.tmp$$" && mv -f "$1.tmp$$" "$1"
}
export -f unshare
find "$DIR/GameData" -type f \
     \( -name '*.cfg' -o -name '*.json' -o -name '*.txt' -o -name '*.version' \) \
     -exec bash -c 'unshare "$0"' {} \;
for f in "$DIR/settings.cfg" "$DIR/Physics.cfg" "$DIR/buildID64.txt" "$DIR/timescale.txt"; do unshare "$f"; done
find "$DIR/saves" "$DIR/Ships" -type f -exec bash -c 'unshare "$0"' {} \;
# The tracked reference saves (../saves/), not whatever base/ copied from the
# live install -- see syncSaves.sh for why clones must not drift.
"$HERE/syncSaves.sh" push "$N"
# PluginData/KSPBurst* is a generated, version-keyed, read-only cache: shared.

# --- this clone's kRPC ports ----------------------------------------------
K="$DIR/GameData/kRPC/PluginData/settings.cfg"
"$HERE/setports.py" "$K" "$RPC" "$STREAM"
grep -qE "autoStartServers = True" "$K" || { echo "autostart not set" >&2; exit 1; }

# --- its own wine prefix --------------------------------------------------
# One prefix per instance: wine rewrites system.reg/user.reg in place, and a
# shared prefix would have N processes racing on them.
if [ -d "$PREFIX" ]; then
  echo "  reusing existing $PREFIX"
elif [ -d "$SRCPREFIX" ]; then
  cp -a "$SRCPREFIX" "$REALPREFIX" && ln -s "$REALPREFIX" "$PREFIX"
else
  echo "  no prefix at $SRCPREFIX -- umu will build one on first launch"
  mkdir -p "$REALPREFIX" && ln -s "$REALPREFIX" "$PREFIX"
fi

# Part textures are not physics: drop them from the clone (its own hardlinks
# only; base/ keeps them).  2026-10-02: GameData 2.4 -> 1.1 GB, boots in 40 s,
# flies the bench as before; RSS ~unchanged at TEXTURE_QUALITY 3.
# NOT in the planet mods: TPR (in the live game since KSP Retooled) keeps its
# terrain heightmaps as .dds/.png, and a missing heightmap changes the ground
# under the vessel (Kopernicus logs "[OD] ERROR: Failed to load map").
KEEP=( -not -path "*/GameData/TPR/*" -not -path "*/GameData/Kopernicus*" \
       -not -path "*/GameData/MiniSystem/*" -not -path "*/GameData/000_*" )
find "$DIR/GameData" -iname "*.dds" "${KEEP[@]}" -delete
find "$DIR/GameData" -iname "*.png" -not -path "*kRPC*" \
  -not -path "*Boosterland*" "${KEEP[@]}" -delete
rm -rf "$DIR/GameData/KSPCommunityFixes/PluginData/TextureCache"

printf '%s\n' "$RPC" > "$DIR/.rpc_port"
printf '%s\n' "$STREAM" > "$DIR/.stream_port"

echo "  disk   : $(du -sh --exclude=PluginData "$REALDIR" | cut -f1) private (+ hardlinks into base/)"
# Registration is by path, so a re-clone keeps it; a new number is adopted here.
kspfarm info "ksp$N" >/dev/null 2>&1 || kspfarm adopt "$REALDIR" --prefix "$REALPREFIX" >/dev/null
kspfarm set "ksp$N" --pre-start "$HERE/prune.sh" >/dev/null
echo "  launch : kspfarm start ksp$N"
