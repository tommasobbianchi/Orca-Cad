#!/bin/bash
# One hash of the CAD sources and their proofs.  stamp.sh           = the working tree (what a build compiles)
#                                                stamp.sh <commit>  = that commit (what a push publishes)
cd "$(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --show-toplevel)" || exit 2
paths="src/libslic3r/CAD src/slic3r/GUI/CAD scripts/CAD/proof"
if [ -n "${1:-}" ]; then
    git ls-tree -r "$1" -- $paths | awk '{print $3, $4}'
else
    git ls-files -co --exclude-standard -- $paths | while read -r f; do
        [ -f "$f" ] && echo "$(git hash-object "$f") $f"
    done
fi | grep -v __pycache__ | LC_ALL=C sort -k2 | sha256sum | cut -d' ' -f1
