#!/bin/bash
# The gate every build goes through:  scripts/CAD/proof/gate.sh path/to/orca-slicer [profile-dir]
#   1. a tool that is new in DesignOffer.hpp gets its case written (gen.py)
#   2. every case runs against the app on a private virtual display
#   3. exit 0 only if every case passes and every tool is either proved or in the (shrink-only) backlog
# The profile dir is a datadir with the setup wizard already completed; it is copied, never modified.
set -u
BIN=${1:?usage: gate.sh path/to/orca-slicer [profile-dir]}
PROFILE=${2:-${ORCA_PROOF_PROFILE:-$HOME/.local/share/orca-cad-proof/profile}}
HERE=$(cd "$(dirname "$0")" && pwd)
[ -d "$PROFILE" ] || { echo "no profile at $PROFILE: run the app once, finish the wizard, copy its datadir there"; exit 2; }

WORK=$(mktemp -d)
N=${ORCA_PROOF_DISPLAY:-17}
SOCK=$WORK/mcp.sock
cp -a "$PROFILE" "$WORK/datadir"
rm -f "$WORK/datadir/OrcaSlicer.conf.lock"
Xvfb :$N -screen 0 1920x1080x24 -nolisten tcp >"$WORK/xvfb.log" 2>&1 &
trap 'kill $(jobs -p) 2>/dev/null; rm -rf "$WORK"' EXIT
export DISPLAY=:$N ORCA_CAD_MCP=$SOCK ORCA_CAD_MCP_UI=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export GTK_IM_MODULE=gtk-im-context-simple WEBKIT_DISABLE_COMPOSITING_MODE=1 WEBKIT_DISABLE_DMABUF_RENDERER=1
export SSL_CERT_FILE=${SSL_CERT_FILE:-/etc/ssl/certs/ca-certificates.crt}
nap() { read -r -t "$1" < <(tail -f /dev/null); }
nap 2
"$BIN" --datadir "$WORK/datadir" >"$WORK/app.log" 2>&1 &
APP=$!

# Startup dialogs have no socket to answer them: certificate (Yes), restore (No), network plug-in (Skip).
for _ in $(seq 40); do [ -S "$SOCK" ] && break; nap 3; timeout 5 xdotool mousemove 1192 583 click 1; done
[ -S "$SOCK" ] || { echo "the app never opened its socket"; tail -5 "$WORK/app.log"; exit 2; }
nap 6
for at in "1219 582" "1104 632"; do timeout 5 xdotool mousemove $at click 1; nap 2; done

rc=0
python3 "$HERE/gen.py" --sock "$SOCK" || rc=1
python3 "$HERE/proof.py" "$SOCK" || rc=1
python3 "$HERE/proof.py" --coverage || rc=1
kill -0 $APP 2>/dev/null || { echo "FAIL the app died during the proof"; tail -20 "$WORK/app.log"; rc=1; }
if [ $rc = 0 ]; then   # the stamp the pre-push hook asks for: these sources, proved
    "$HERE/stamp.sh" >> "$(git -C "$HERE" rev-parse --git-common-dir)/cad-proof-ok"
fi
echo "gate rc=$rc"
exit $rc
