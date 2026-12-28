# Finger Manipulation Study | Instructional Script

**First draft for the researcher.** Read the block quotes and the selected task
cue aloud. Everything else is for you. Use the same wording and demonstrations
for each participant. Follow the order shown for their **User ID**.

## 1. Before the participant arrives

- [ ]  Prepare the participant and advisor consent forms, hand measurement tools,
  gift card and receipt form.
- [ ]  Check both objects (50 mm and 80 mm), the calibration platform and the
  participant display. Verify live tracking and all three force signals.
- [ ]  Select the assigned **User ID**. Check the first object size and task
  against the participant's assignment.

**Session plan.** For each size, run one practice trial per task, then 10 formal
trials per task in the assigned order. Across both sizes, that gives 8 practice
trials and 80 formal trials. If every break runs in full, the current schedules
include 59 minutes of rest alone. Check the planned session length
against the consent materials.

**Draft assumption to review.** The finger gaiting demonstration assumes
participants reposition one fingertip at a time.

## 2. Welcome and consent

> Thank you for coming in. We're studying how people use their fingers to turn
> objects of different sizes. You'll use your thumb, index finger and middle
> finger to turn two objects, one 50 millimeters across and the other 80.
> You'll do 8 practice trials and 80 formal trials, with breaks in between.
> During both practice and formal trials, we'll record how your fingers and
> the object move and how much force and torque each finger applies.
>
> Taking part is voluntary. You can ask questions, take a break or stop at any
> time. If you feel any discomfort, please stop moving and let me know.
>
> Let's go through the consent form together. What questions do you have before
> you decide whether to take part?

Review the study consent materials, including the expected time and compensation.
Complete the participant and advisor signatures before collecting measurements.

## 3. Pre-study questionnaire, hand measurements and equipment

Run `python3 -m utils.gui.questionnaire` from the project root. Keep the
terminal open and select the participant's assigned number in the browser.

> Before we begin, please select your biological sex or choose “Prefer not to
> answer.” Then rate how familiar you are with robotics and haptics separately.
> Haptics refers to technology that lets you feel touch or force feedback.
> For each field, zero means you're not at all familiar and ten means you're
> extremely familiar.

> I'd like to measure the length and width of the hand you'll use today. Please
> place that hand flat here and relax your fingers.

Enter hand length and width in millimeters. Choose **Review answers**, verify
the participant number and select **Save questionnaire**. A blank row saves
immediately. If an overwrite warning appears, verify the number again. Choose
**Overwrite** only when replacing an existing response intentionally. Otherwise,
choose **Cancel**. After the page confirms the save to `user_information.csv`,
choose **Start over**.

Set up the finger sensors and point to the three labeled
contact areas on the object. Use the [rotation diagram](docs/images/roll_pitch_yaw.png)
if helpful.

> When it's time to pick up the object, put your thumb here, your index finger
> here and your middle finger here. How does the equipment feel? Is anything
> pulling on your hand or getting in the way?

## 4. Show one complete cycle

Demonstrate the first assigned task from the participant's viewpoint. Show
the angle and dashed line during the first practice when they become visible.

> The model on the screen moves with the object. Imagine a rod running through
> the object along the solid arrow. Turn the object around that rod. The curved
> arrow shows the positive direction. You can start each cycle in either
> direction.
>
> We'll call your starting position neutral. Watch one full cycle. I start at
> neutral, turn to one side, come back through neutral, turn to the other side
> and return to neutral. That's one cycle. On the next cycle, I can start
> the same way or go the other way first.
>
> The cycle angle shows a plus or minus sign as you turn. The small range
> around zero is the neutral zone. Turn beyond that zone on each side. You
> don't need to pause at either end.
>
> For roll, pitch and yaw, keep all three fingertips on the object throughout
> the cycle. During finger gaiting, you'll lift and move one fingertip at a time.
>
> When the black dashed line appears, it shows the axis you're actually turning
> around. Try to keep it lined up with the solid arrow. The counter shows your
> progress toward the end of the trial.
>
> Before we start, could you talk me through one cycle?

If needed, repeat the demonstration. Explain the two countdowns once.

> When you see “Pick up the object,” you'll have 10 seconds to pick it up and
> find a comfortable starting position. Choose one that lets you turn in both
> directions. When you see “Hold the object at neutral,” hold it still for
> 3 seconds. The position at the end of that countdown becomes your neutral
> for this trial. Wait for the rotation prompt before you start turning.

## 5. Run each object block

Read this introduction for each object. Say “50” or “80” for [size].

> We'll use the [size]-millimeter object for this part. You'll practice each of
> the four movements once. Each practice trial ends after 20 counted cycles.
> Then you'll do 40 shorter trials, with 5 counted cycles each. The screen
> will tell you which movement comes next.

### Before every practice and formal trial

**Calibrate.** Check the upcoming trial and object. Give the following prompts
in order.

> Please leave the object on the table and keep your fingers off it while I
> zero the force sensors.

With all three force sensors unloaded and still, select **Force bias**.
Wait for confirmation before moving to the platform.

> Now place each finger flat on the platform in the direction I show you.
> Keep that finger still until I tell you to lift it.

Guide each finger in turn. Confirm **Thumb frame bias**, **Index frame bias**
and **Middle frame bias** for this trial. Repeat all four calibrations for
every new recording, including a retry after recording has started.

**Name the task.** Read the matching cue. Demonstrate each new movement during
practice. Ask for the **maximum comfortable range of motion** on every Roll,
Pitch and Yaw trial with both objects. The screen has no target angle.


| Task           | Read aloud                                                                                                                                                                                              |
| -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Roll           | “For roll, use your fingers to turn the object around the red X axis. Go as far as you comfortably can in each direction.”                                                                            |
| Pitch          | “For pitch, use your fingers to turn the object around the green Y axis. Go as far as you comfortably can in each direction.”                                                                         |
| Yaw            | “For yaw, use your fingers to turn the object around the blue Z axis, like turning a dial. Go as far as you comfortably can in each direction.”                                                       |
| Finger gaiting | “For finger gaiting, turn the object around the blue Z axis. Move one fingertip at a time to a new spot while the other fingers support the object. Do this on both the positive and negative turns.” |

**Start.** Wait for the start prompt. Keep the participant window in focus.

> When you're ready, press the space bar once. Follow the two countdowns, then
> repeat the cycle until the screen says the trial is complete.

### Between trials

> Please put the object down and relax your hand. Let me know if you'd like
> more time.

Explain the timer at the first break.

> The timer shows how much of your break is left. Pressing the space bar
> during a break skips the remaining time and can start the next countdown.
> If the screen asks you to wait, I'll finish the sensor checks first.

Allow 90 seconds after each practice trial, including the last practice before
formal trials. Allow 30 seconds between formal trials, with a 2-minute break
after trials 20 and 60. Use a single 5-minute break to switch objects after
trial 40. The study ends after trial 80. You can calibrate for the upcoming
trial during each break.

**After the fourth practice with each size**

> That finishes practice for this size. What questions do you have about the
> movements or the screen? We'll now use the same movements for 5 counted
> cycles per trial.

**After the first object**

> You've finished this size. We'll take a break, then switch to the other
> object and practice all four movements again.

## 6. If a trial is interrupted

Use the matching prompt only when needed.

**Cycle not counted because of axis error**

> That cycle didn't count. Start again from neutral and turn either way
> first. Keep the dashed line close to the solid arrow.

**Finger lost contact during roll, pitch or yaw**

> That cycle didn't count. Please put the object down and take all three
> fingers off it. Wait for the screen to say “Object released” before you
> pick it up again. Keep all three fingertips in contact as you turn.

**Object released**

> When you're ready, pick the object back up. Use the first 5 seconds to
> adjust your grip and find a comfortable starting position. When the next
> countdown begins, hold still for 3 seconds. That's your new neutral.
> Then start a full cycle in either direction. Your completed cycles still count.

**Tracking lost**

> Please pause and hold the object still if you can. I'll let you know when
> tracking is back.

If a neutral countdown restarts, wait for it to finish before giving the next
prompt. Otherwise, point out the new neutral as soon as tracking recovers.

> Tracking is back. This is your new neutral. Start a fresh cycle from here
> in either direction. Your completed cycles still count.

**Discomfort or a request to stop**

> Please set the object down and rest your hand. We'll stop here.

Stop the trial. Respect the participant's decision to end the session. If they
requested a break, check that they want to continue before resuming.

## 7. Close the session

> That concludes today's session. I'll help you remove the sensors. How does
> your hand feel? Do you have any questions or anything you'd like to tell us
> about the tasks? Thank you for your time.

Verify that the last recording has finished saving. Follow the study's
compensation procedure. Ask for a receipt signature only when the participant
receives the gift card. If the card is unavailable, leave the receipt unsigned
until delivery.
