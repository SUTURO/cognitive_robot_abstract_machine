---
name: run-tests
description: Run tests of the cognitive_robot_abstract_machine repository safely - one package at a time, with a memory cap, a few workers and no ORM regeneration. Use whenever tests of a CRAM package (giskardpy, coraplex, robokudo, semantic_digital_twin, krrood, physics_simulators, cramph, segmind, experiments) have to be run, in the main checkout or a worktree.
allowed-tools: Bash, Read, Grep, Glob
---

# Run CRAM tests

```bash
.claude/skills/run-tests/scripts/run_tests.sh [options] TEST_PATH... [-- PYTEST_ARGUMENTS...]
```

| Option | Default | Meaning |
|---|---|---|
| `--checkout DIR` | the git checkout of the current folder | checkout or worktree to test |
| `--memory SIZE` | `16G` | the run is killed when it needs more, not the machine |
| `--workers N` | `4` | xdist workers; `0` for tests that use the graphics card |
| `--as-ci` | off | sets `CI=true`, so tests that only run in CI (most MuJoCo tests) run too |

Example: `run_tests.sh test/robokudo_test/test_laundry -- -k cloth_shift`

Run it with the project's Python environment, and ROS if the tests need it, active. It puts the packages of the checkout first on `PYTHONPATH`, so a worktree tests its own code. A new worktree lacks the compiled parts of packages, which git ignores: if an import of one fails, copy them from the installed checkout or build them.

## Rules

- One package or a few test directories per call, never all of `test/`. The script refuses that. Wait for one run to finish before starting the next.
- The script refuses to start if less memory is free than the cap. Look at what else is running; stop only programs you started yourself.
- Never change a failing test to make it pass. Fix the code, or ask.
- Report failures with their output. Some tests are skipped outside CI: say so, or use `--as-ci`.
- If an ORM interface is out of date, run `scripts/regenerate_all_orm.py` in that checkout with its root on `PYTHONPATH`. Never edit or read the generated files.
