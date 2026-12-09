# Spider TODO

Branch: `movement`. Start-up (from `walk`), keyboard controls and square demo are uncommitted as of 2026-12-09.

## Before anything else
- [ ] Commit the current work on `movement`
- [ ] `make` on the board (only syntax-checked + simulated on the Mac so far)

## Start-up (Init / Standup), test on the robot
- [ ] Run Init while holding the robot: legs should go flat from any position
- [ ] Watch for `WARNING: motor N never reported ready` lines, note which motor numbers
  - all 18 -> check 12 V servo power and that the FPGA was programmed at boot
  - one or a few -> check that servo's cable / channel
- [ ] Watch the ankles on the first jump: INIT_ANKLE = -80 is 10 deg from the servo limit (PDF warns about hyperextension)
- [ ] Hold-in-the-air vs belly start: walk branch started on the belly on purpose. If holding goes badly, change the first prompt in Main.cpp back
- [ ] Standup: knees rise to 30 first (feet should stay off the floor), then ankles fold down and lift the body. Check the feet don't touch during step 1 and the body comes up level in step 2
- [ ] Optional: test whether the HIGH_DUR register reads back the last duty cycle. If it does, Init could start each servo there instead of jumping

- [ ] Leg test (runs after Standup, or press `t`): each leg lifts and drops in turn, body stays level

## Gait
- [ ] Check the hip sign: run Stand and look at a front leg
  - points forward -> fix only the "positive = forward" comment in Movement.h
  - points back toward the middle leg -> flip the sign in stanceHip(), then retest with STRIDE_SCALE_MIDDLE = 1.0
- [ ] Tune stride on the floor: HIP_STRIDE_MAX (12.5, sweep is 2x this) and STRIDE_SCALE_MIDDLE (0.7)

## Turning / square demo
- [ ] Calibrate DEG_PER_TURN_STEP (placeholder 15, likely ~half now after the stride cut):
      press `d` 10 times, measure total turn, divide by 10
- [ ] Run `p` (square) and check the corners are ~90 deg
- [ ] Adjust SQUARE_SIDE_STEPS (5) to fit the demo space
