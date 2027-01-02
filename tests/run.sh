#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# xhci-legacy.device's test suite (README.md).
#
#   run.sh host [pytest options]    the logic tier (the driver's own sources under vamos)
#                                   and the code gates; no Amiga.
#
# It builds on emu68-common's test harness, which the stack installs to
# <stack>/install/share/emu68-testing ($EMU68_TESTING names another place): build the stack first.
# The first run creates tests/.venv from the harness's requirements.txt.
set -e
here=$(cd "$(dirname "$0")" && pwd)
harness=${EMU68_TESTING:-$here/../../../install/share/emu68-testing}
if [ ! -f "$harness/emu68test/plugin.py" ]; then
    echo "run.sh: no test harness in $harness: build the stack (scripts/docker-build.sh --target emu68-common)" >&2
    exit 10
fi
if [ -f "$here/../../emu68-common/testing/check-installed.sh" ]; then      # not in a checkout of its own
    sh "$here/../../emu68-common/testing/check-installed.sh" "$harness" || exit 10
fi
venv="$here/.venv"
if [ ! -x "$venv/bin/python" ]; then
    python3 -m venv "$venv"
    "$venv/bin/pip" install -q -r "$harness/requirements.txt"
fi
export PYTHONPATH="$harness${PYTHONPATH:+:$PYTHONPATH}"
tier=${1:-host}
[ $# -gt 0 ] && shift
cd "$here"
case "$tier" in
    host)
        exec "$venv/bin/python" -m pytest logic gates "$@"
        ;;
    *)
        echo "usage: run.sh host [pytest options]" >&2
        exit 20
        ;;
esac
