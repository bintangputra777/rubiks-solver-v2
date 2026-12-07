# Rubik's Cube Solver v2

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?ref=gr3weejb)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/bintangputra777/rubiks-solver-v2/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?ref=gr3weejb)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/bintangputra777/rubiks-solver-v2/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?ref=gr3weejb)

An anytime Kociemba two-phase solver in a single TypeScript file, built for
make.fun's Rubik's Cube solver bounty. It enumerates phase-1 endpoints at
increasing depth, prioritises them by their phase-2 lower bound, and solves
phase 2 optimally with IDA* over combined-coordinate pruning tables
(twist×slice, flip×slice, twist×flip, corner×slice-perm, edge×slice-perm).
The search repeats over all 24 cube rotations × {normal, inverse} and over
heuristic-ranked pre-move pairs and triples, keeping a global incumbent.
Pattern databases (full corner permutation×twist, two 6-edge groups) then
drive optimal window polishing of the incumbent and a weighted-A* pass, so
it routinely beats the plain two-phase baseline by several moves.

All budgets are counted work (generated transitions), never the wall clock,
so two runs on the same input write byte-identical outputs. Every table is
generated at runtime from the cubie model; nothing is precomputed on disk.

Run: `node main.ts` with `/input/<id>/cube.txt` present (or
`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` set), writes
`/output/<id>/solution.txt`.
