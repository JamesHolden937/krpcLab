#!/usr/bin/env bash
# krpcSetup.sh [--client] [--no-live] -- the kRPC release krpcLab flies,
# installed everywhere it flies:
#
#   client  krpc==VERSION from PyPI into .venv and .venv-pypy (whichever
#           exist).  --client: only this.
#   server  the release's mod zip into ~/kspfarm/{base,stockref,krpclab/ksp*}
#           and the live game (~/KSP-Retooled, or KSP_LIVE; --no-live skips
#           it), wherever the DLLs differ from the release's: GameData/kRPC
#           replaced, each install's PluginData (its port) kept.  Then
#           launcherMod is rebuilt against it.
#
# Games must be stopped for the server part.  The zip is kept in .krpc090/
# (git-ignored; fetched with gh).
set -euo pipefail
VERSION=0.9.0
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FARM="${KSPFARM:-$HOME/kspfarm}"
LIVE="${KSP_LIVE:-$HOME/KSP-Retooled}"
CACHE="$ROOT/.krpc090"
client_only=0; live=1
for a in "$@"; do case "$a" in --client) client_only=1 ;; --no-live) live=0 ;;
    *) echo "unknown argument $a" >&2; exit 2 ;; esac; done

for v in .venv .venv-pypy; do
    [ -x "$ROOT/$v/bin/pip" ] || continue
    # forced: a pre-release build calls itself 0.9.0 too
    "$ROOT/$v/bin/pip" install -q --force-reinstall --no-deps "krpc==$VERSION"
    "$ROOT/$v/bin/pip" install -q -r "$ROOT/requirements.txt"
    echo "client: $v $("$ROOT/$v/bin/python" -c 'import krpc; print(krpc.__version__)')"
done
[ "$client_only" = 1 ] && exit 0

# only games whose GameData this replaces count (other projects' farm instances may run)
if pgrepf -a 'KSP_x64.exe' | grep -qE 'kspfarm.(krpclab|base|stockref)|KSP-Retooled'; then
    echo "a krpcLab game is running: stop it first" >&2; exit 1; fi
ZIP="$CACHE/krpc-$VERSION.zip"
[ -f "$ZIP" ] || gh release download "v$VERSION" --repo krpc/krpc -p "krpc-$VERSION.zip" -D "$CACHE"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
unzip -q "$ZIP" -d "$TMP"
games=("$FARM/base" "$FARM/stockref" "$FARM"/krpclab/ksp[0-9]*)
[ "$live" = 1 ] && games+=("$LIVE")
for d in "${games[@]}"; do
    g="$d/GameData"; [ -d "$g/kRPC" ] || continue
    same=1
    for f in "$TMP"/GameData/kRPC/*.dll; do
        cmp -s "$f" "$g/kRPC/$(basename "$f")" || same=0
    done
    if [ "$same" = 1 ]; then echo "server: $d already $VERSION"; continue; fi
    rm -rf "$TMP/pd"
    [ -d "$g/kRPC/PluginData" ] && cp -a "$g/kRPC/PluginData" "$TMP/pd"
    rm -rf "$g/kRPC"; cp -a "$TMP/GameData/kRPC" "$g/kRPC"
    if [ -d "$TMP/pd" ]; then rm -rf "$g/kRPC/PluginData"; mv "$TMP/pd" "$g/kRPC/PluginData"; fi
    echo "server: $d -> $VERSION"
done
"$ROOT/launcherMod/build.sh"
