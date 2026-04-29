# Architecture

Jeff is organized into two main layers: a high-level robot controller and a low-level motor controller.

## High-Level Controller

The high-level controller runs on the Jetson Orin Nano. It is responsible for:

- Recording user speech through push-to-talk input.
- Transcribing speech into text.
- Passing conversation context to a local language model.
- Capturing camera frames when vision is needed.
- Running object detection for navigation targets.
- Speaking responses back to the user.
- Sending approved movement commands to the Arduino.

This layer handles perception and decision-making, but it does not directly drive the motors.

## Low-Level Motor Controller

The Arduino layer receives serial commands and controls the physical robot hardware. It is responsible for:

- Driving forward and backward.
- Turning by a requested direction and angle.
- Running timed movement.
- Running encoder-based movement.
- Reporting position and distance readings.
- Stopping the motors.
- Triggering an emergency stop when the ultrasonic sensor detects a close obstacle.

This split keeps the AI and perception code separate from the timing-sensitive motor behavior.

## Command Contract

Jeff's language model is instructed to speak naturally and only add a silent movement command when the user explicitly asks the robot to move.

Example command categories:

- Drive for a duration.
- Drive by encoder ticks.
- Turn left or right.
- Stop.
- Check distance.
- Report position.

The spoken reply and the motor command are treated as different outputs. That makes the robot feel conversational while keeping physical actions deliberate.

## Navigation Flow

When asked to move toward an object, Jeff follows a loop:

1. Match the spoken target to a known object class.
2. Capture a camera frame.
3. Detect the target object.
4. Turn until the object is centered.
5. Drive forward in small steps.
6. Check distance and object size.
7. Stop when the robot is close enough or an obstacle is detected.

