---
name: robot-interface
description: Map of the Wuji Hand 2's MCP tools, its 20 joints and what each one does, the limits the backend enforces, how contact and grasping show in the replies, and what a refusal, a handled stop or a fault means. Read first, before any hand motion or hand code.
---

# Wuji Hand 2: robot interface

A real dexterous hand, fixed in place (it is not on an arm, so it cannot reach for
things: objects are placed in or near it), with a person nearby who can cut its power.
Five fingers, 20 joints, position-controlled with a current (effort) limit. Two colour
cameras watch it. You reach the hand only through these tools; the backend behind them
checks every command and cannot be changed from the workspace.

## Joints

Joint names are `{finger}_S{1..4}`; angles in radians. Indices (status, recordings):
thumb 0-3, index 4-7, middle 8-11, ring 12-15, pinky 16-19.

| Finger | S1 | S2 | S3 | S4 |
|---|---|---|---|---|
| thumb | base rotation across the palm (abduction / adduction), -68..74 deg | base sideways swing, -85..40 deg | MCP flex, -60..90 deg | IP (tip) flex, -60..90 deg |
| index, middle, ring, pinky | MCP (knuckle) flex, -60..90 deg | sideways spread, -40..40 deg | PIP (middle joint) flex, -60..120 deg | DIP (tip joint) flex, -60..90 deg |

- The ranges are the vendor's (Wuji Hand 2 Control Guide). The backend allows targets
  5 deg inside them; `{{ robot.status }}` → `limits` gives the exact radians.
- All joints at 0 is the preset `open`. The direction of each joint (which sign bends
  towards the palm) and the exact motion of the two thumb base joints are not documented
  beyond the labels above: before relying on one, move it by a small amount (0.1-0.2
  rad), look at both cameras, and write the result in `memory/TIPS.md`. Later sessions
  find it in the skill library.
- The thumb crosses the palm and can hit the index and middle fingers. Bring it in
  gradually and look before it nears them.

## Tools

| Tool | Arming | Use it for |
|---|---|---|
| `{{ robot.status }}` | no | measured joints, setpoints and `effort_a` per finger, `in_contact`, arming (`motion`), `enabled`, `limits`, `joint_errors`, `safety` (fault, events), `settings`, cameras and `sensors` |
| `{{ robot.observe }}` | no | both cameras now; saves `runtime/frames/<frame_id>/<camera>.jpg` and `meta.json` (joint angles at capture) |
| `wuji_check` | no | would a `wuji_move_joints` request be accepted? the resolved targets, largest step, planned duration, or the refusal |
| `wuji_move_joints` | yes | move fingers (`fingers: {index: {positions: [S1, S2, S3, S4]}}`, or `{preset: "open"}`, or `relative: true` offsets) and single joints (`joints: {"index_S1": 0.6}`, top-level `relative` for these) together |
| `{{ robot.stream }}` | no | frames and joint states from the last 10 minutes ([live-stream](../live-stream/SKILL.md)) |
| `wuji_hold` | never needed | keep every setpoint; `release: true` sets each setpoint to the measured angle so fingers stop pressing (a held object can drop) |

`wuji_move_joints` details:
- Every named joint moves on one smooth profile and they finish together, at most
  `settings.joint_speed_radps`; `speed_radps` slows it down. Joints you do not name keep
  their setpoint.
- At most `settings.max_joint_step_rad` per joint per call; split larger moves.
- The reply has `seconds`, `planned_s`, `settled`, `max_joint_error_rad`, `contact`, any
  `blocked_rad` with a `warning`, and the new state (`joints`, `setpoint`, `effort_a`,
  `in_contact`).

## Contact and grasping

The hand has no touch sensors in this setup. Contact shows as a finger **lagging its
setpoint** (it cannot get there) or **drawing current** (pressing):

- `in_contact` (every reply and status): fingers where a joint lags its setpoint by more
  than `settings.contact_lag_rad`, or draws at least `settings.contact_effort_a`.
- `stop_on_contact: true` on `wuji_move_joints`: while closing, a finger that shows
  contact for 3 control periods in a row stops there and keeps its setpoint, so it keeps
  pressing; the reply lists it under `contact` with `after_s`, `lag_rad` and `effort_a`.
  The other fingers continue. This is how to grasp: close the fingers that should hold
  the object with `stop_on_contact`, then check `contact` and both camera views.
- Grip force comes from that pressing and is capped by the effort limit
  (`settings.effort_limit_a`, set by the operator). To grip firmer, move a contacting
  finger at most 0.1 rad further and check `effort_a`; never keep commanding deeper.
- Without `stop_on_contact`, a joint that stops short of its target (an obstacle, another
  finger) is re-targeted to where it stopped, so it stops pressing, and the reply has
  `blocked_rad` and a `warning`. Do not resend the same target.
- Opening a finger, a preset `open`, or `wuji_hold` with `release` lets go of what it
  holds.

The thresholds come from the measurements in "Measured on this hand". Still confirm each contact
in the images before trusting it: a finger blocked by another finger also draws current.

## What the backend enforces

- Targets inside the joint ranges minus 5 deg; finite numbers; at most
  `settings.max_joint_step_rad` per joint per call; speed at most
  `settings.joint_speed_radps`.
- Every control period of a motion: operator arming, joint state younger than 0.2 s, no
  joint errors.
- Connecting moved nothing. The joints come up at the first armed motion (`enable_steps`
  in status) and hold where they were; from then on they always hold their setpoint.
- Gains and the effort limit are the operator's settings (`settings`): no tool changes
  them, and unknown arguments are refused.
- A joint error, or lost joint state while the joints are up, is a **fault**: the
  session is disarmed and the joints are switched off (the fingers go limp).

## Reading errors

A failed tool returns its whole error: `{type, operation, stage, reason}`, plus
`robot_state` when it failed during a motion.

| You see | Meaning | Do |
|---|---|---|
| `stage: validation` | refused before anything moved (limits, step size, arming, unknown argument) | fix the cause named in `reason` |
| `stage: robot_execution` with `robot_state` and a backend reason (disarmed, stale state) | handled stop: the setpoints stay where they were last sent | observe, find the cause, plan from `robot_state`; do not resend the same target unchanged |
| `reason` names joint errors, or `safety.fault` is set | fault: disarmed, joints off | no motion; `request_operator` (kind `help`) and wait |
| `stage: robot_execution`, an SDK message with a traceback | the hand's software failed during the motion | read it, then `{{ robot.status }}` and `{{ robot.observe }}`; tell the operator if it repeats |

## Arming

Motion refuses with `motion is not armed` until the operator arms the session. Ask with
`request_operator` (kind `help`), say what you will do, and wait. Never try to work around
arming.

## Measured on this hand

Characterized 2026-11-30 on WH2JA01260814020 (wuji-sdk 2026.11.9), kp 3.0, kd 0.05, effort limit 0.5 A:

- Free moves of 0.15 rad take 0.32 s and end 0.01-0.04 rad short of the target; the offset is
  repeatable (a joint aimed at 0.5 rad ended at 0.4626 five times, spread 0.0003 rad).
  `ring_S2` (spread) stops up to 0.07 rad short even in free air: not a contact.
- Lag behind the setpoint while moving freely: at most 0.083 rad, at any speed.
- Current: at most 0.25 A moving freely; about 0.44 A when a finger met a rigid object;
  0.39-0.41 A while pressing on it. **Contact shows as current, not lag**: at contact the lag
  was about 0.08 rad, the same as in free motion.
- Disarming mid-motion stops within one control period; the hand then holds with no drift.

## From code

`api.runtime.Context` reaches the same tools (`MCP_SESSION.md`), e.g.
`{{ robot.motion_example }}` or, to close a finger until it touches,
`{{ robot.grasp_example }}`. Calls are serialized with yours; check every reply and stop
on the first unexpected one.