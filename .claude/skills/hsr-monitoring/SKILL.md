---
name: hsr-monitoring
description: Watch the running HSR through its ROS 2 data in a loop - dropouts, delays, tracking errors, aborted goals, localization jumps, wrist force, battery, diagnostics, log errors, vanished nodes - find causes, and propose fixes or improvements. It only listens and never commands the robot. Use whenever the developer works with the real robot and wants it monitored, watched or kept an eye on, asks what is wrong with the robot right now, why a run on the robot failed or is slow, what could be improved in how it runs, or wants a health check before a demo or the RoboCup. Also works on a played bag. To compare a recorded run with simulation use real-vs-sim.
allowed-tools: Bash, Read, Write, Grep, Glob, Monitor, TaskStop, ScheduleWakeup, PushNotification
---

# Watch the running HSR

## Only listen

A moving robot can hurt people, and the person beside it doesn't know what you are doing. So during monitoring:

- No `ros2 topic pub`, service calls, action goals, parameter changes, controller or lifecycle switches; no stopping or starting of nodes; no login on the robot.
- Don't deploy a fix to the running robot. Propose it, and change code only after approval, in a separate worktree.
- This is **not a safety system**. Alerts reach the user after seconds, or not at all. Say so once at the start: the person at the robot keeps the emergency stop in hand.
- If something looks dangerous (strong force, a joint far off its target, localization jumping while driving), tell the user at once and plainly to stop the robot, before any analysis. Use PushNotification too.
- Don't subscribe to pictures or point clouds for long; they load the robot's network and can cause the very dropouts you are looking for. A single picture is fine if it answers a question.

## 1. Start

Ask, unless clear: what will the robot do, and is it working normally now? Activate ROS and the project's Python environment, set `ROS_DOMAIN_ID` to that of the robot, and `F` to a new folder outside the repository.

```bash
.claude/skills/hsr-monitoring/scripts/start.sh $F            # Bash, run_in_background
.claude/skills/hsr-monitoring/scripts/alerts.sh $F           # Monitor, timeout_ms 1800000
```

The listener runs on its own and keeps its statistics. The Monitor only passes on new alerts; when it expires, start `alerts.sh` again, and it goes on where it stopped.

**Normal state:** without one, slow or missing topics go unnoticed. If `summary.md` says none is known, ask whether the robot is fine right now, then run once with `--learn` (60 s, best with some movement). Never learn while something is wrong: the fault would become the norm. Learn again after changes to robot, network or sensors.

After 20 s, read `$F/summary.md`: are the expected topics there? What is "not watched here"? Tell the user in two sentences what is watched and what isn't. No alerts from a topic nobody publishes means nothing.

## 2. The loop

Two things wake you:

- **An alert:** look into it now (step 3).
- **A regular look** every 20 to 30 minutes, for what no single alert shows. If the user started this with `/loop`, use ScheduleWakeup; otherwise do it whenever the Monitor expires. Compare `summary.md` and `history.csv` with the last look: rates that sink slowly, goals that take longer, a battery that won't last, a warning that is becoming more frequent.

Keep the findings in `$F/findings.md`, since the conversation may be shortened during a long watch:

```markdown
## 3. Dropouts while driving            (open | explained | fix proposed | solved | not a problem)
Seen: 11 times 14:02-14:31, up to 3.3 s, all topics at once
Cause: suspected - Wi-Fi; against it: ...
Proposal: ...
```

Read it before writing to the user, and don't report a finding twice unless it changed. If nothing is new, stay silent or say so in one line.

## 3. From alert to cause

First ask whether it is real: the monitor's own trouble ("the monitor itself was stuck"), a command line tool that ended, an action the user stopped, a planned restart.

Then look at what happened just before it, in `events.jsonl`. The first event is usually the cause and the later ones its consequences.

| Alert | Look at |
|---|---|
| several topics silent at once | network, robot PC, this PC (`ping`, `uptime`); not the sensors |
| one topic silent | its node: still there? its log? |
| messages are old | clocks (constant) or network load (varying) |
| slow topic | load on the publisher, too many subscribers |
| joint off its target | collision, force limit, target beyond the joint's limits, too fast a motion |
| goal aborted | log of the action server in the same second; then our code that sent it |
| localization jumped | people or moved furniture in the laser's view, wheel slip, wrong map |
| wrist force jumped | contact; right after a grasp it may be intended |
| beyond limits | robot description and real robot differ; the finger springs are known for it |

Then read the code that is running, on the branch that is running there. Ask which one if it isn't clear. State a cause as proven only if you have shown it; otherwise call it a suspicion and name the observation that would decide it. If the user can try something at the robot, say exactly what.

Record what you can't explain: propose a `ros2 bag record` command with the topics concerned, for the user to run.

## 4. Propose

**Fixes** are for things that go wrong. **Improvements** are for things that work but could be better, and need a number from the watch, not a general idea:

- standing without a goal: 34 % of the time → prepare the next step while moving
- one action takes 9 s in the median and 25 s at worst → what differs in the slow ones?
- a goal that succeeds only after retries, a warning a hundred times a minute, a camera sending more pictures than RoboKudo uses

For each: what was observed (with times and counts), the cause and how sure it is, the change with file and line, the expected gain, the risk, and how to test it. Test in simulation first (`simulation-tests`, `real-vs-sim`), on the robot only with the user beside it.

Order by safety, then what breaks the task, then time lost. Few and well-founded beats many. Say when nothing needs changing.

Ask or look up who already works on a part before proposing something parallel to it.

## 5. End

When the user is done, the robot is off, or the time agreed on is over: stop your own Monitor and listener with TaskStop, never other programs. Then report: how long and what was watched, what went wrong and how often, causes proven and suspected, proposals in order, what wasn't covered. Give the folder's path. Ask which proposals to carry out.

## Settings

`watch_robot.py --help` lists the limits (`--force`, `--tracking`, `--jump`, `--battery`, `--delay`). They are starting values and were not tuned on the real HSR; if one is too sensitive, change it, and tell the user. Topics are recognised by their message type. Other types aren't read, so battery or force may be missing even though the robot publishes them: compare with `ros2 topic list -t`.

To try it with a bag, keep it away from the robot: `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, then `ros2 bag play BAG`.
