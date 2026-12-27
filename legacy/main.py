import os
import re

# Suppress ARM SVE / cpuinfo EINVAL noise before torch loads
_nfd = os.open(os.devnull, os.O_WRONLY)
_sfd = os.dup(2)
os.dup2(_nfd, 2); os.close(_nfd)
import torch
os.dup2(_sfd, 2); os.close(_sfd)

torch.backends.cudnn.enabled = False  # cuDNN 9.3 incompatible with jp61 torch wheel
os.environ["ORT_LOGGING_LEVEL"] = "3"  # suppress ONNX Runtime GPU discovery warning

# Module imports (vision.py suppresses ultralytics stderr internally)
from config import CAMERA_INDEX, CONTINUOUS_CAPTURE_INTERVAL
from camera import CameraManager
from audio import record_audio, transcribe, speak, speech_queue
from llm import stream_ollama, parse_command
from arduino import send_command, get_distance
from navigation import go_to, extract_navigation_target
from command_parser import is_movement_request, parse_movement_command

camera = CameraManager(CAMERA_INDEX, CONTINUOUS_CAPTURE_INTERVAL)

print("Jeff is ready. Say 'Jeff ...' to command. Ctrl+C to quit.\n")
while True:

    dist = get_distance()
    if 0 < dist < 5:
        send_command("stop")
        speak("Obstacle detected.")

    try:
        audio = record_audio()
        text = transcribe(audio)
        if not text:
            continue

        clean = text.strip()
        if not re.match(r'^(?:hey\s+)?jeff\b', clean, re.IGNORECASE):
            print(f"(no wake word: {clean})")
            continue
        text = re.sub(r'^(?:hey\s+)?jeff[,.]?\s*', '', clean, flags=re.IGNORECASE).strip()
        if not text:
            continue

        print(f"You: {text}")

        nav_target = extract_navigation_target(text)
        if nav_target:
            go_to(nav_target, camera)
            print()
            continue

        if is_movement_request(text):
            cmd = parse_movement_command(text)
            if cmd:
                print(f"Jeff: [CMD:{cmd}]")
                send_command(cmd)
                print()
                continue

        if camera.is_continuous_toggle(text):
            state = camera.toggle_continuous()
            msg = "Continuous vision on. I'll keep watching." if state else "Continuous vision off."
            print(f"Jeff: {msg}")
            speak(msg)
            speech_queue.join()
            print()
            continue

        image_b64 = None
        if camera.is_vision_request(text):
            print("[Vision] Capturing frame...")
            camera.capture_frame()
            image_b64 = camera.get_latest_frame_b64()
        elif camera.continuous:
            image_b64 = camera.get_latest_frame_b64()

        print("Jeff: ", end="", flush=True)

        buffer = ""
        full_reply = ""
        cmd_sent = False
        for token in stream_ollama(text, image_b64=image_b64):
            print(token, end="", flush=True)
            buffer += token
            full_reply += token

            if not cmd_sent:
                try:
                    _, cmd = parse_command(full_reply)
                    if cmd and cmd.strip() != "distance":
                        send_command(cmd)
                        cmd_sent = True
                except ValueError:
                    pass

            for sep in (". ", "? ", "! ", "\n"):
                if sep in buffer:
                    parts = buffer.split(sep, 1)
                    sentence = parts[0].strip()
                    if sentence:
                        speak(sentence)
                    buffer = parts[1]

        clean_buffer, _ = parse_command(buffer.strip())
        if clean_buffer:
            speak(clean_buffer)

        speech_queue.join()

        full_reply, cmd = parse_command(full_reply)
        if cmd:
            if cmd.strip() == "distance":
                dist = get_distance()
                print(f"[Distance] {dist} cm")
                speak(f"{dist} centimeters")
            elif not cmd_sent:
                send_command(cmd)

        print("\n")
    except KeyboardInterrupt:
        print("\nBye!")
        camera.release()
        break
