# Jeff

Jeff is a physical companion robot project built around voice interaction, computer vision, local AI, and real motor control.

This repository is a portfolio showcase. It describes the work, architecture, and technical decisions without publishing the full robot source code, local model files, CAD files, or Jetson disk images.

## Project Summary

Jeff combines a Jetson Orin Nano, Arduino-based motor control, a camera, microphone, speaker, ultrasonic sensing, and local AI models into a small interactive robot.

The goal was to make a robot that could listen, respond naturally, see its environment, and move only when explicitly asked.

## What I Built

- Voice interaction with push-to-talk recording, speech-to-text, and text-to-speech.
- A local AI conversation loop using an Ollama-hosted language model.
- A movement command contract that separates spoken replies from physical robot actions.
- Camera-based visual awareness for questions about the robot's surroundings.
- YOLO object detection for identifying visible objects.
- Object-aware navigation toward spoken targets such as "go to the bottle."
- Serial communication between the Jetson-side controller and Arduino motor firmware.
- Arduino motor control for timed driving, encoder-based movement, turning, stopping, and speed changes.
- Ultrasonic obstacle detection for emergency stop behavior.
- Physical integration around Jetson Orin Nano hardware and enclosure references.

## System Overview

```mermaid
flowchart LR
    User[User voice] --> Mic[Microphone]
    Mic --> STT[Speech-to-text]
    STT --> Controller[Robot controller]
    Camera[Camera] --> Controller
    Controller --> LLM[Local language model]
    Controller --> Vision[Object detection]
    Controller --> TTS[Text-to-speech]
    Controller --> Serial[Serial command link]
    Serial --> Arduino[Arduino firmware]
    Arduino --> Motors[Drive motors]
    Arduino --> Sensor[Ultrasonic safety sensor]
```

## Technical Highlights

- Local-first design: speech, vision, and language processing were designed to run locally rather than relying on a cloud API.
- Safe movement behavior: the robot only acts on explicit movement requests and uses a separate command format for motor actions.
- Vision-guided navigation: camera detections are converted into small steering and driving steps.
- Hardware/software bridge: high-level AI decisions are translated into low-level Arduino commands over serial.
- Portfolio-friendly packaging: heavy binaries and private development files are intentionally left out.

## Documentation

- [Architecture](docs/architecture.md)
- [Build Notes](docs/setup.md)
- [Jetson Setup Notes](notes/jetson-setup.md)

## Tech Stack

- Python
- Arduino / C++
- NVIDIA Jetson Orin Nano
- Ollama
- Whisper speech-to-text
- Piper text-to-speech
- Ultralytics YOLO
- OpenCV
- Adafruit Motor Shield
- Ultrasonic distance sensing

## Status

Jeff is a working prototype and portfolio project. The focus of this repository is to document the system design and engineering work without exposing the full implementation or large local assets.

