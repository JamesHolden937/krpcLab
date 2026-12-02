#!/usr/bin/env bash
# stripTextures.sh -- a kspfarm recipe step (ksp.toml), run in the new instance's folder: drop part textures, which
# are not physics (2026-10-02: GameData 2.4 -> 1.1 GB, boots in 40 s, flies the bench as before; RSS ~unchanged
# at TEXTURE_QUALITY 3). NOT every png/dds: planet mods keep theirs. TPR (in the live game since KSP Retooled)
# keeps its terrain heightmaps as .dds/.png, and a missing heightmap changes the ground under the vessel
# (Kopernicus logs "[OD] ERROR: Failed to load map"). kRPC and Boosterland keep their pngs too.
set -euo pipefail
cd "${KSPFARM_DIR:-.}"
KEEP=( -not -path "*/GameData/TPR/*" -not -path "*/GameData/Kopernicus*" \
       -not -path "*/GameData/MiniSystem/*" -not -path "*/GameData/000_*" )
find GameData -iname "*.dds" "${KEEP[@]}" -delete
find GameData -iname "*.png" -not -path "*kRPC*" -not -path "*Boosterland*" "${KEEP[@]}" -delete
rm -rf GameData/KSPCommunityFixes/PluginData/TextureCache
