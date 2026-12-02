# Design tool proofs

Every Design tool is used the way a user uses it, then checked:

| check | meaning |
|---|---|
| builds | the tool adds a feature and changes the model, with no error |
| follows | editing the sketch afterwards gives the same solid as building it with the new value from the start |
| undo | undo and redo restore exactly |
| reload | save and reopen is identical, and still follows a sketch edit |
| suppress | suppressing the feature gives the previous model back |

`follows` is the rule that matters most: **a feature never owns a copy of the lines it came from, it refers to them.**

Tools used inside a sketch (`SKETCH = True` in the case) have their own contract: **acts** (the entities or constraints
change the way the case's `check` says), **commits** (leaving the sketch keeps exactly that), **undo**, **reload**.

## Run

    scripts/CAD/proof/gate.sh build/src/Release/orca-slicer

The last step of the gate is `../check-dim-variable.py`: it drives the GUI to type a variable into a sketch dimension, extrudes, changes the variable and fails unless the body follows (`ORCA_DIMVAR_SABOTAGE=1` is its negative test).

Needs `Xvfb`, `xdotool` and a datadir with the setup wizard already completed (`ORCA_PROOF_PROFILE`).
A pass leaves a stamp for the CAD sources it ran on; the `pre-push` hook refuses CAD changes without one:

    ln -s "$PWD/scripts/CAD/proof/pre-push" "$(git rev-parse --git-common-dir)/hooks/pre-push"

## A new tool

A tool added to `DesignOffer.hpp` without a case fails the gate (and the `cad_proof_coverage` ctest).
`gen.py <verb>` writes the case with a coding agent and then runs it itself; `gen.py <verb> --skeleton` only writes the frame.
`backlog.txt` lists the tools that had no case when the gate was introduced. It may only shrink.
