#!/usr/bin/env bash
# prune.sh -- ksp<n>'s kspfarm pre-start step (mkclone.sh registers it): load only what the reference saves and
# craft files use (partstrip.py; docs/testInstances.md "Pruning"), re-derived from saves/ before every boot.
# `kspfarm start ... --env PRUNE=0` boots the full clone.  A failure here never blocks the boot.
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
N="${KSPFARM_INSTANCE#ksp}"
if [ "${PRUNE:-1}" = 0 ]; then
  "$HERE/partstrip.py" "$N" --undo || echo "ksp$N prune: partstrip.py --undo failed" >&2
else
  "$HERE/partstrip.py" "$N" | tail -n1 | sed "s/^/ksp$N prune: /" ||
    echo "ksp$N prune: partstrip.py failed; booting as it was" >&2
fi
exit 0
