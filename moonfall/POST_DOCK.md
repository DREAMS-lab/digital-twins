# Flying the docked stack

The normal Interstellar mission ends after capture. To let Moonfall act as a tug,
give the mission an explicit ending, e.g.:

> Execute the interstellar mission at +100 deg/s on vision, then despin and move 10 m forward and 1 m up.

The dry run should end `translated`, not `docked`. Both distances are in metres,
relative to the combined center of mass at capture: forward is orbital
along-track (+X), up is radially away from the Moon (+Z). They are **not**
body axes. A single capture-relative waypoint is supported, not a general
orbital transfer planner.

After the joint reports attached, the station gets zero wrench. Moonfall damps
all three angular rates, holds the resulting attitude, and follows a rest-to-rest
reference using its own thrusters. Its thrust also produces torque about the
stack center; the controller compensates for that lever arm. The cameras are
no longer useful for translation once welded. In vision mode the post-latch
controller uses Moonfall's local PX4 odometry and measured nozzle forces;
in truth mode it uses simulator odometry. Ground truth independently grades both.

For success the pair must remain attached, station nozzles must be quiet after
the handoff transient, and the final displacement must be within 0.10 m, with
speed below 0.02 m/s and angular rate below 1 deg/s, for five simulation seconds.
The run JSONL logs the center displacement, navigation and truth errors, rates,
and measured nozzle output in `despin`, `translate` and `settle`. Losing the
latch or navigation fails the run; capture by itself does not count. Normal
mission cleanup disarms both craft. The stack then coasts: reaching +1 m radial
is **not** insertion into a higher circular orbit.

## Flight check, +100 deg/s
Run `llm_20261209_004326_244191807` flew the full vision approach. Capture was
at 148.3 s (2.64 cm / 0.32° attach error); translation began at 152.0 s.
At 261.5 s the mission finished `translated`. Final measured displacement was
(+9.954, +0.033, +0.977) m. Peak sampled truth error, speed and three-axis rate
in the last five seconds were 6.13 cm, 1.30 cm/s and 0.832 deg/s. Station
nozzle output stayed zero after the one-second handoff allowance. The local
estimator reset counter changed in flight; measured-thrust propagation across
that reset kept the target in its capture frame. These are results for this
run, not a qualification of the whole allowed spin range.

The truth-guided cross-check `llm_20261209_005054_171430947` physically reached
(+9.999, −0.0005, +1.009) m, but its process aborted during teardown after
printing the terminal result. The supervisor correctly marked that run failed.
The controller now stops the camera workers and the executor before publishing
its final result; a nonzero process exit is still a failure.

On `llm_20261209_005656_848149305` the clean exit worked, but vision/PX4
odometry underestimated the final error (2.4 cm estimated, 16.6 cm measured).
The physical gate correctly timed out. Where recent tag fixes are available,
the controller now estimates the capture origin from several pre-contact
station sightings in the chaser's local frame; a reset counter change without
a position jump no longer introduces a permanent origin correction.

On the revised build a full-approach trial timed out before latching. To
isolate the new ending, `llm_20261209_011217_987255661` then flew **from the
hold** on vision at +100 deg/s. Capture used 86 recent station fixes, and
translation started 3.78 s after attachment. The terminal five-second window
passed: sampled maxima 9.58 cm, 1.96 cm/s and 0.853 deg/s, with zero measured
station nozzle output. Final displacement (+10.063, −0.072, +0.997) m.
Supervisor: `completed`, terminal `translated`, clean process exit.
This is a demonstrated maneuver, not a claim that every full approach latches.
