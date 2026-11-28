#!/bin/sh
# pypysetup.sh -- the PyPy environment the simulator's fast path flies in.
#
#   .pypy/        a portable PyPy (download pypy3.11 for linux64 and unpack it
#                 here, or point PYPY at any pypy3)
#   .venv-pypy/   krpc (requirements.txt) under it, plus krpclab.pth: this
#                 checkout on its path.
#
# Both are git-ignored.  Re-run after moving the repository: the .pth holds
# its absolute path.
set -eu
cd "$(dirname "$0")/../.."
PYPY=${PYPY:-$(ls -d .pypy/pypy3*/bin/pypy3 2>/dev/null | head -1)}
[ -n "$PYPY" ] || { echo "no PyPy: unpack one under .pypy/ or set PYPY" >&2; exit 1; }
[ -x .venv-pypy/bin/python ] || "$PYPY" -m venv .venv-pypy
.venv-pypy/bin/python -c "import krpc" 2>/dev/null || .venv-pypy/bin/pip install -q -r requirements.txt
SITE=$(.venv-pypy/bin/python -c "import sysconfig; print(sysconfig.get_paths()['purelib'])")
rm -f "$SITE/kspsim_fastclient.pth"
pwd > "$SITE/krpclab.pth"
echo "wrote $SITE/krpclab.pth"
.venv-pypy/bin/python -c "import krpc; print('krpc', krpc.__version__)"
