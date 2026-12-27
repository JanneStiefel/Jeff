import os

# Suppress ultralytics stderr noise on ARM
_nfd = os.open(os.devnull, os.O_WRONLY)
_sfd = os.dup(2)
os.dup2(_nfd, 2); os.close(_nfd)
from ultralytics import YOLO
os.dup2(_sfd, 2); os.close(_sfd)

yolo_model = YOLO("yolo11n.pt")
COCO_NAMES = yolo_model.names  # {0: 'person', 1: 'bicycle', ...}

def match_coco_class(target):
    """Fuzzy-match a spoken target to the closest COCO class name. Returns class index or None."""
    target = target.lower().strip()
    for idx, name in COCO_NAMES.items():
        if name == target:
            return idx
    for idx, name in COCO_NAMES.items():
        if name in target or target in name:
            return idx
    return None
