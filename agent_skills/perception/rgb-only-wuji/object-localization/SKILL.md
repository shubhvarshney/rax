---
name: object-localization
description: Where an object is relative to the Wuji Hand 2's palm and fingers, from the two colour cameras (no depth, no camera calibration) and from finger contact. Use before choosing which fingers close on an object and how far.
---

# Object localization (two colour views, no depth)

This setup has no depth and no camera calibration: `{{ robot.observe }}` saves colour
images of {{ robot.cameras | join(' and ') }} and the joint angles at capture
(`runtime/frames/<frame_id>/meta.json`), but no camera poses. You cannot turn a pixel
into metres. The hand does not move through space, so you do not need metric positions:
what matters is where the object sits **relative to the palm and each finger**.

Preview images are downscaled: full-resolution = preview pixel / `preview_scale` (from
the `{{ robot.observe }}` reply).

## From the images

- Use both views. One view hides depth along its line of sight; the other view resolves
  it. Note for each camera which way is towards the palm, the fingertips, the thumb and
  the pinky (record it once in `memory/TIPS.md`).
- Describe the object by the hand's own landmarks: which fingers it lies under or
  between, how far along the fingers (base, middle, tips), and how far from the palm
  compared with a finger's width or a joint's length.
- Check by moving: bend one finger a small amount towards where you think the object is,
  observe both views, and see whether the finger approaches it as expected.

## By touch

A finger closing with `stop_on_contact` stops where it meets the object, and its joint
angles at contact (`contact` and `joints` in the reply) tell you where the object
surface is for that finger. Close slowly (`speed_radps` well below the cap) so a light
object is not pushed away, and confirm each contact in both views. Repeating the same
closing on the same object should give similar angles; record them with the object's
description in `memory/TIPS.md`.

## When positions go stale

The object can shift when a finger touches it, and people place and remove objects.
After any contact or pause, observe again; check recent changes with
`{{ robot.stream }}` ([live-stream](../live-stream/SKILL.md)).