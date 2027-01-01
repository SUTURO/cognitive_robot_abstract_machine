---
name: simulation-tests
description: Write and run simulation tests for CRAM robot demos - tests that run a whole demo or one step of it in physics (MuJoCo) and check high-level goals (the milk stands on the table, the shirt is folded) or small details (grasp offsets, sliding in the hand, a perceived position against the true one). Use whenever the developer wants a demo, action, grasp, fold or perception step tested, verified or protected against regressions in simulation, asks whether a demo still works after a change, wants pass limits or success rates over several runs, or a bug only shows up while the robot moves. For just running existing tests use run-tests.
allowed-tools: Bash, Read, Write, Edit, Grep, Glob
---

# Simulation tests

Unit tests check the parts. A simulation test checks that the robot reaches the goal with them. It is slower and its limits are harder to choose, so it needs more care to be worth its time.

## 1. Decide what to check

Settle these before writing code, from the request, the demo and earlier results:

- **Goals:** what a person would look at to call the demo a success, measured on the object: where it ends, its shape, that it isn't dropped.
- **Details:** the quantities that decide whether the goal is reached, each measured at the step where it arises: hand to object at the moment of grasping, sliding while carried, a detected keypoint against the true one, force, collision.

Test both. A goal shows *that* something broke, a detail shows *where*. In one folding run, the only sign of the cause was a side grasp 59 mm off the cloth, long before the bad fold.

Ask the user for the limits of goals, since only they know what is good enough. Propose limits for details from measurements (step 4). Don't add a limit the user hasn't seen without naming it in the report.

## 2. Pick the smallest form that shows it

| Form | When | Where it lives |
|---|---|---|
| **One step** | the question is about one action, grasp or detector | pytest, scene built in a fixture, up to about 30 s |
| **Whole demo** | the steps have to work together, and the demo takes up to about 2 minutes | pytest, module `test/coraplex_test/test_<demo>.py` |
| **Checked runs** | minutes per run, a graphics card, licensed models, or results that vary from run to run | expectations file beside the demo, checked with `check_runs.py` |

A step test may start from a saved state (`MujocoSim.take_snapshot`), so that the steps before it don't have to run. Never hide a "checked runs" demo in pytest with a skip that is always true: it looks tested and isn't.

## 3a. In pytest

Read these in the repository first and reuse them:
- `test/coraplex_test/test_hsr_mujoco_demo.py`: runs a whole demo, a `RobotDemonstration` whose `run()` returns the world
- `test/plan_running.py` (`perform_in_physics`) and the `simulated_hsrb` fixture in `test/coraplex_test/conftest.py`: one action in physics
- `test/pytest_environment.py`: `runs_in_continuous_integration()`. MuJoCo tests are skipped outside CI, and also need a skip if the robot's description isn't installed.

`references/example_test.py` shows a detail that is watched during a whole demo.

- **Compare with the simulation's truth, never with what the robot believes.** `MujocoSim` copies the physics into the world after each step, so forward kinematics on that world is true. Poses from RoboKudo, goals and remembered positions are beliefs. Cloth is read from the simulator's vertices.
- **Run the real demo.** Subclass it or change its fields, don't copy its steps into the test. If it can't be imported and run with parameters, making that possible is part of the work: propose it.
- **Record during the run** if the detail is gone at the end, and choose the time window by a physical event (lifted, fingers closed), not by step numbers or a rough distance. Check that the window isn't empty.
- **Fix all randomness:** seeds, `SAMPLING_SEED`, layouts as parameters.
- **One behaviour per test.** If several tests need the same long run, share it with a module-scoped fixture.
- `AGENTS.md` applies: sections, docstrings, type hints, enum members instead of retyped names, fixtures from `conftest.py`.
- Code that can't run in CI (graphics card, credentials, licensed weights) isn't a pytest test; use 3b.

## 3b. Checked runs

The demo must write its numbers to `RUN/log.json`, and what it prints belongs into `RUN.log` beside the folder. Write down the true values next to the perceived ones. If a number is missing there, add it to the demo rather than reading it from printed text.

```bash
.claude/skills/simulation-tests/scripts/check_runs.py EXPECTATIONS.json RUN...
```

Its `--help` explains the format; `references/example_expectations.json` shows every kind of expectation. A missing value counts as not met, so a run that stopped early can't pass.

- Start the runs one at a time in the background. Vary what will vary on the real robot: layout, camera error, friction.
- Decide the number of runs, `needed` and the limits **before** looking at the results. Never leave out a run or repeat a bad one; if a run is invalid because the PC failed, say so.
- Ten runs say little: 8 of 10 fits a true rate of 49 to 94 %. Report the interval, and don't call one version better than another if theirs overlap widely.

## 4. Choose the limits

1. Run the healthy demo at least twice. If the numbers are identical, one run per test is enough. If not, find the source of randomness, or use several runs.
2. Break the demo a little, on purpose, in the way the test should catch: a grasp 2 cm off, less friction, a shifted camera, a detector that sees nothing. Measure again.
3. Put the limit between the two, and write both numbers into the test's docstring.

A limit far above the measured value lets regressions through unnoticed: a test that allowed 2 cm passed with a grip that slid 50 % more, while the demo was really within 2 mm. A limit right at the measured value fails with the next harmless change, or on another computer. If healthy and broken overlap, the quantity is the wrong one.

## 5. Prove that the test can fail

Run the finished test against the broken demo, see it fail **for its own reason**, not because an earlier check stopped the demo, then restore the demo and see it pass. Only then is the test worth its running time. Do this in a scratch worktree, so a deliberate fault can't end up in a commit.

If a new test fails on the healthy demo, it may have found a real bug. Investigate, and report it. Don't widen the limit, and never change an existing failing test without asking.

## 6. Run and report

```bash
.claude/skills/run-tests/scripts/run_tests.sh --as-ci --workers 0 TEST_FILE -- --durations=5
```

`--as-ci` matters: without it MuJoCo tests are skipped and the run still looks green. Read the summary for `passed`, not just for the absence of `failed`.

Look at a video or picture of at least one run when goals are about shape. Numbers can be met by a heap.

Report:
- a table with what is checked, the limit, healthy value, broken value, seconds
- which fault each test was shown to catch
- what is *not* covered, above all what differs on the real robot: a simulation test shows that the logic works under the simulated physics, no more
- for checked runs, the table from `check_runs.py` with every run

Commit, push or change CI workflows only if the user asks for it. Name the added CI time.
