# Build Notes

These notes summarize the hardware and software pieces used in Jeff without publishing the full implementation.

## Hardware

- NVIDIA Jetson Orin Nano for high-level control.
- Arduino-compatible microcontroller for motor control.
- Adafruit Motor Shield setup for DC motors.
- Two drive motors with encoder feedback.
- Ultrasonic distance sensor for front-facing safety checks.
- Camera for visual awareness and object detection.
- Microphone and speaker for voice interaction.

## Software Components

- Speech-to-text for turning recorded voice into text.
- Local language model for conversation and command reasoning.
- Text-to-speech for Jeff's spoken replies.
- Computer vision for camera capture and object detection.
- Serial protocol for communication between Jetson and Arduino.
- Arduino firmware for motor control and emergency stopping.

## Design Decisions

- Keep heavy model files out of the public repository.
- Keep the full robot source code private while documenting the system architecture.
- Treat physical movement as an explicit command, not a side effect of normal conversation.
- Use the Arduino for hardware timing and motor safety.
- Use the Jetson for perception, AI, and orchestration.

