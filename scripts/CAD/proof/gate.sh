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
trap 'kill $(jobs -p) 2>/dev/null; rm -rf "$WORK"' EXIT
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe ORCA_CAD_MCP_UI=1
export GTK_IM_MODULE=gtk-im-context-simple WEBKIT_DISABLE_COMPOSITING_MODE=1 WEBKIT_DISABLE_DMABUF_RENDERER=1
export SSL_CERT_FILE=${SSL_CERT_FILE:-/etc/ssl/certs/ca-certificates.crt}
nap() { read -r -t "$1" < <(tail -f /dev/null); }

# launch_app <display number> <tag>: a private Xvfb, a copy of the profile, the app, startup dialogs dismissed.
# Sets APP, SOCK, N and exports DISPLAY / ORCA_CAD_MCP for the instance.
launch_app() {
    N=$1; SOCK=$WORK/mcp-$2.sock
    cp -a "$PROFILE" "$WORK/datadir-$2"
    rm -f "$WORK/datadir-$2/OrcaSlicer.conf.lock"
    Xvfb :$N -screen 0 1920x1080x24 -nolisten tcp >"$WORK/xvfb-$2.log" 2>&1 &
    export DISPLAY=:$N ORCA_CAD_MCP=$SOCK
    nap 2
    "$BIN" --datadir "$WORK/datadir-$2" >"$WORK/app-$2.log" 2>&1 &
    APP=$!
    # Startup dialogs have no socket to answer them: certificate (Yes), restore (No), network plug-in (Skip).
    for _ in $(seq 40); do [ -S "$SOCK" ] && break; nap 3; timeout 5 xdotool mousemove 1192 583 click 1; done
    [ -S "$SOCK" ] || { echo "the app never opened its socket"; tail -5 "$WORK/app-$2.log"; exit 2; }
    nap 6
    for at in "1219 582" "1104 632"; do timeout 5 xdotool mousemove $at click 1; nap 2; done
}

# the tool table the app is compiled from must be exactly what the atlas generates: no tool added by hand
python3 "$HERE/../gen_offer_table.py" --check || { echo "gate rc=1"; exit 1; }

launch_app ${ORCA_PROOF_DISPLAY:-17} main
APP1=$APP; SOCK1=$SOCK; APPLOG=$WORK/app-main.log

rc=0
python3 "$HERE/gen.py" --sock "$SOCK1" || rc=1
python3 "$HERE/proof.py" "$SOCK1" || rc=1
python3 "$HERE/proof.py" --coverage || rc=1
python3 "$HERE/../check-push-pull.py" "$SOCK1" || rc=1
python3 "$HERE/../check-fixes.py" "$SOCK1" || rc=1
kill -0 $APP1 2>/dev/null || { echo "FAIL the app died during the proof"; tail -20 "$APPLOG"; rc=1; }
kill $APP1 2>/dev/null
# Parametric follow (a variable typed into a sketch dimension keeps driving the body) on a FRESH second app: it
# drives the GUI, so it must not depend on whatever state the proof cases left in the first one.
launch_app ${ORCA_PROOF_DISPLAY2:-18} dimvar
ORCA_PROOF_DISPLAY=$N timeout 170 python3 "$HERE/../check-dim-variable.py" || rc=1
if [ $rc = 0 ]; then   # the stamp the pre-push hook asks for: these sources, proved
    "$HERE/stamp.sh" >> "$(git -C "$HERE" rev-parse --git-common-dir)/cad-proof-ok"
fi
echo "gate rc=$rc"
exit $rc
