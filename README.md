[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/argasap87/makefun-rubiks-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/argasap87/makefun-rubiks-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube solver

A fast, deterministic Rubik's Cube solver written from scratch in pure
Node 22 (no dependencies, no network), built for make.fun's
[Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
bounty ($150 in USDC).

It implements Herbert Kociemba's two-phase algorithm independently: own
cubie model, own coordinate tables, own pruning tables computed at startup
by BFS (corner/edge orientation + slice pairs for phase 1, corner/edge
permutation + slice-permutation pairs for phase 2), and an IDA* search that
first finds any solution of at most 22 moves, then improves it under a
fixed deterministic node budget — trying 21, 20, 19 moves and so on — so
two runs on the same set write identical bytes.

On the kit's practice set it scores **659,560 / 1,000,000** (solutions of
18–21 moves), above the house baseline's 585,405, in ~23 seconds for all
10 cubes — well inside the 60-second sandbox budget.

## Run it

```sh
# practice set (the kit's own inputs)
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `/input/<id>/cube.txt` (a 54-letter Kociemba facelet
string) for every instance and writes `/output/<id>/solution.txt` (moves
separated by spaces, half-turn metric). `MAKEFUN_INPUT_DIR` and
`MAKEFUN_OUTPUT_DIR` override the paths, as the kit's starter does.

## License

MIT — see [LICENSE](LICENSE).
