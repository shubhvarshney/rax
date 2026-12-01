# Grasp a block

A rigid block (describe it: size, colour) will be placed in the hand's palm by the operator.

Goal: grasp the block with the fingers so that it is held securely, keep holding it for
10 seconds without it slipping, then release it into the operator's hand.

- Ask the operator to place the block with `request_operator` (kind `reset`), and say how
  the hand is posed when you are ready for it. Ask again to have it taken before you open.
- Success: both camera views show the block held between fingers and palm for the full
  10 seconds, and it has not moved relative to the hand.
- Then automate it: a controller that grasps a block placed the same way, from a fresh
  start, verified in several runs with operator resets.