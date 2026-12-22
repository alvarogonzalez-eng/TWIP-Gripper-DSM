# Reflections and lessons learned

This page collects what we learned while building TWIP-Gripper-DSM. The first
part lists the technical lessons the whole team agrees on. In the second part each
member writes, in their own words, what they learned, what frustrated them and
what they would tell someone starting a similar project.

## Team lessons

1. **Check every sensor sign before tuning anything.** One wheel encoder counted
   in the opposite direction. The speed estimate was wrong and the controller
   looked like the problem. A two-minute bench test (wheels in the air, positive
   duty, both counts must increase) finds this immediately.
2. **A heavier robot is a different plant.** Adding a power bank raised the mass
   to 4.8 kg and the CoM to 0.22 m. The mass-length product grew by 55 %, the
   torque margin fell from 1.7 to 1.1, and gains that worked well now saturated
   the motors. Recompute the torque margin and re-identify the model whenever the
   mass or the CoM changes.
3. **Saturation is the real limit of a linear controller.** When the motors spend
   20 % of the time at full duty, no amount of LQR tuning helps. Scheduling the
   gains (soft near upright, strong only while falling) gave both less vibration
   and more recovery.
4. **Dead zones are rarely symmetric.** The wheels did not start at the same duty
   in both directions, which shifted the axle 15–37 cm during turns. Identify the
   dead zone per wheel and per direction.
5. **Filtering is a trade-off, not a free improvement.** The IMU low-pass filter
   removed gearbox vibration but added about 8 ms of delay to the gyro. Every
   filter in the loop must be included in the stability analysis.
6. **Keep the real-time loop alone.** Vision, HMI and logging must never block the
   10 ms loop. Reading them without blocking keeps their latency out of the
   control period, and powering the Raspberry Pi from its own power bank isolates
   it from motor transients.
7. **Log everything, every period.** The 100 Hz logs were what allowed us to find
   the encoder sign, the saturation and the dead-zone asymmetry. Without data
   there is only guessing.
8. **Watch the battery.** Below 13.2 V the robot could not climb the ramp, and
   below 10 V the myRIO reset in the middle of a test.



## Alvaro Valentino Gonzalez Llanos

This project taught me as much about teamwork as about engineering. We often
struggled to deliver on time, and I am convinced that most of our conflicts
would have been avoided if we had started earlier and met every week to bring
our ideas together. On the technical side, building and debugging a robot that
we designed ourselves improved my mechatronics skills, and identifying the
plant with a grey-box model, a method I had not used before, improved my
control skills. What frustrated me most was time. The payload version looks
much better than the base robot, but its control results were not as good: we
made that change in the last week and there was no time left to make the
controller work properly. With better organisation and clearer leadership we
could have achieved much more. My advice: plan the schedule from day one with
internal deadlines before each deliverable, meet every week even when there is
little to report, and freeze the hardware early, because every mechanical
change sends the control work back to the start.
