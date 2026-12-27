import time
import cv2
from vision import yolo_model, COCO_NAMES, match_coco_class
from arduino import send_command, get_distance
from audio import speak, speech_queue

def extract_navigation_target(text):
    lower = text.lower()
    for trigger in ["drive to", "go to", "navigate to", "move to", "head to"]:
        if trigger in lower:
            idx = lower.index(trigger) + len(trigger)
            return text[idx:].strip()
    return None

def go_to(target, camera):
    """YOLO-based navigation: detect target object and drive toward it."""
    class_idx = match_coco_class(target)
    if class_idx is None:
        speak(f"I don't know what {target} looks like.")
        print(f"[GoTo] No COCO class match for '{target}'")
        return

    yolo_model.to('cuda')

    class_name = COCO_NAMES[class_idx]
    print(f"[GoTo] Target: '{target}' → YOLO class '{class_name}' (id {class_idx})")
    speak(f"Going to {class_name}")
    speech_queue.join()

    ARRIVAL_DIST = 20
    ARRIVAL_AREA_RATIO = 0.30
    MAX_STEPS = 50
    CONF_THRESHOLD = 0.5
    MEMORY_SIZE = 3
    NOT_FOUND_TURNS = 0

    memory = []

    for step in range(MAX_STEPS):
        frame = camera.capture_frame()
        if frame is None:
            print("[GoTo] No camera frame, stopping")
            break

        FRAME_H, FRAME_W = frame.shape[:2]
        CENTER_MIN = FRAME_W * 0.375
        CENTER_MAX = FRAME_W * 0.625

        results = yolo_model(frame, verbose=False)
        detections = results[0].boxes

        annotated_frame = results[0].plot()
        cv2.imshow("Jeff - YOLO Navigation", annotated_frame)
        cv2.waitKey(1)

        target_boxes = [b for b in detections
                        if int(b.cls[0]) == class_idx and float(b.conf[0]) >= CONF_THRESHOLD]

        if not target_boxes:
            if memory:
                last_cx, last_area = memory[-1]
                print(f"[GoTo] Step {step}: target lost, using memory (cx={last_cx:.0f}, {len(memory)} frames ago)")
                memory.pop(0) if len(memory) > 1 else memory.clear()

                if last_area / (FRAME_W * FRAME_H) > 0.15:
                    send_command("drive_timed 400 150")
                    time.sleep(0.3)
                else:
                    if last_cx < 320:
                        send_command("turnx -1 15")
                    else:
                        send_command("turnx 1 15")
                    time.sleep(0.3)
                continue

            NOT_FOUND_TURNS += 1
            print(f"[GoTo] Step {step}: target not found, turning to search ({NOT_FOUND_TURNS})")
            if NOT_FOUND_TURNS > 12:
                speak(f"I can't find the {class_name}.")
                break
            send_command("turnx 1 30")
            time.sleep(0.5)
            continue

        NOT_FOUND_TURNS = 0

        best = max(target_boxes, key=lambda b: (b.xyxy[0][2] - b.xyxy[0][0]) * (b.xyxy[0][3] - b.xyxy[0][1]))
        x1, y1, x2, y2 = best.xyxy[0].tolist()
        cx = (x1 + x2) / 2
        box_area = (x2 - x1) * (y2 - y1)
        frame_area = FRAME_W * FRAME_H
        conf = float(best.conf[0])

        memory.append((cx, box_area))
        if len(memory) > MEMORY_SIZE:
            memory.pop(0)

        print(f"[GoTo] Step {step}: cx={cx:.0f}, area={box_area/frame_area:.1%}, conf={conf:.2f}")

        if cx < CENTER_MIN:
            degrees = int(15 + 30 * (CENTER_MIN - cx) / CENTER_MIN)
            degrees = min(degrees, 45)
            print(f"[GoTo] Turning left {degrees}°")
            send_command(f"turnx -1 {degrees}")
            time.sleep(0.3)
        elif cx > CENTER_MAX:
            degrees = int(15 + 30 * (cx - CENTER_MAX) / (FRAME_W - CENTER_MAX))
            degrees = min(degrees, 45)
            print(f"[GoTo] Turning right {degrees}°")
            send_command(f"turnx 1 {degrees}")
            time.sleep(0.3)
        else:
            dist = get_distance()
            print(f"[GoTo] Centered. Distance: {dist} cm")

            if (0 < dist < ARRIVAL_DIST) or (box_area / frame_area > ARRIVAL_AREA_RATIO):
                speak(f"I've reached the {class_name}.")
                speech_queue.join()
                print("[GoTo] Arrived!")
                cv2.destroyAllWindows()
                yolo_model.to('cpu')
                return

            if 0 < dist < 15:
                print("[GoTo] Obstacle ahead, turning to avoid")
                send_command("turnx 1 45")
                time.sleep(0.5)
                continue

            send_command("drive_timed 600 150")
            time.sleep(0.3)

    cv2.destroyAllWindows()
    yolo_model.to('cpu')
    print("[GoTo] Max steps reached or search exhausted")
    speak("I couldn't get there.")
