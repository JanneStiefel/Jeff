"""Map spoken object names onto detector labels."""
import re
from typing import Iterable, Optional

COCO_LABELS = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
    'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat',
    'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack',
    'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball',
    'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard', 'tennis racket',
    'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
    'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair',
    'couch', 'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
    'toothbrush',
]

SYNONYMS = {
    'me': 'person', 'human': 'person', 'man': 'person', 'woman': 'person', 'guy': 'person',
    'people': 'person', 'kid': 'person', 'child': 'person',
    'sofa': 'couch', 'settee': 'couch',
    'television': 'tv', 'telly': 'tv', 'monitor': 'tv', 'screen': 'tv',
    'fridge': 'refrigerator',
    'phone': 'cell phone', 'mobile': 'cell phone', 'smartphone': 'cell phone',
    'plant': 'potted plant', 'flower': 'potted plant',
    'table': 'dining table', 'desk': 'dining table',
    'mug': 'cup', 'glass': 'cup',
    'bag': 'backpack', 'rucksack': 'backpack',
    'ball': 'sports ball', 'football': 'sports ball',
    'teddy': 'teddy bear', 'puppy': 'dog', 'kitty': 'cat', 'kitten': 'cat',
    'computer': 'laptop', 'notebook': 'laptop',
    'bike': 'bicycle',
}

_FILLER = re.compile(r'\b(the|a|an|my|your|that|this|some|please|now|over|there|here)\b')


def clean_target(text: str) -> str:
    """'the red Sofa, please' -> 'red sofa'."""
    text = re.sub(r'[^a-z0-9 ]', ' ', text.lower())
    text = _FILLER.sub(' ', text)
    return ' '.join(text.split())


def canonical_label(text: str, labels: Iterable[str] = COCO_LABELS) -> Optional[str]:
    """Best detector label for a spoken target, matching whole words only.

    Longer labels win, so 'teddy bear' beats 'bear' and 'carrot' never becomes 'car'.
    """
    target = clean_target(text)
    if not target:
        return None
    labels = list(labels)
    if target in labels:
        return target

    words = target.split()
    padded = f' {target} '
    for label in sorted(labels, key=len, reverse=True):
        if f' {label} ' in padded:
            return label
    for word in reversed(words):  # the noun usually comes last
        if word in SYNONYMS and SYNONYMS[word] in labels:
            return SYNONYMS[word]
        if word.endswith('s') and word[:-1] in labels:
            return word[:-1]
    return None
