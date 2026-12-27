"""Rule-based text -> robot command. No LLM, answers in microseconds.

Commands are plain dicts (sent as JSON on /jeff/command):
    {"action": "stop"}
    {"action": "drive", "distance": 0.5}         meters, negative = backward
    {"action": "turn", "angle": 90}              degrees, positive = left
    {"action": "scan"}
    {"action": "explore"}
    {"action": "goto", "target": "chair"}
    {"action": "follow", "target": "person"}
    {"action": "look", "pan": 90, "tilt": 90}    servo degrees
"""
import json
import re
from typing import Optional

from jeff_behavior.targets import clean_target

DEFAULT_DRIVE_M = 0.3
DEFAULT_TURN_DEG = 90

_NUMBER_WORDS = {
    'a': 1, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6, 'seven': 7,
    'eight': 8, 'nine': 9, 'ten': 10, 'fifteen': 15, 'twenty': 20, 'thirty': 30,
    'forty': 40, 'forty five': 45, 'fifty': 50, 'sixty': 60, 'ninety': 90,
    'half': 0.5, 'half a': 0.5, 'a half': 0.5, 'quarter': 0.25,
    'hundred eighty': 180, 'one hundred eighty': 180, 'hundred and eighty': 180,
    'three hundred sixty': 360,
}
_NUM = r'\b(\d+(?:[.,]\d+)?|' + '|'.join(
    sorted((re.escape(w) for w in _NUMBER_WORDS), key=len, reverse=True)) + ')'


def _to_number(token: str) -> float:
    token = token.replace(',', '.')
    if token in _NUMBER_WORDS:
        return float(_NUMBER_WORDS[token])
    return float(token)


def _distance_m(text: str) -> Optional[float]:
    m = re.search(_NUM + r'\s*(cm|centimet(?:er|re)s?|m|met(?:er|re)s?|meter|metre)\b', text)
    if not m:
        return None
    value = _to_number(m.group(1))
    return value / 100.0 if m.group(2).startswith('c') else value


def _angle_deg(text: str) -> Optional[float]:
    m = re.search(_NUM + r'\s*(?:deg(?:ree)?s?|°)', text)
    return _to_number(m.group(1)) if m else None


def _has(text: str, pattern: str) -> bool:
    return re.search(pattern, text) is not None


def parse(text: str) -> Optional[dict]:
    """Turn a typed or transcribed phrase into a command dict, or None."""
    raw = text.strip()
    if raw.startswith('{'):
        try:
            cmd = json.loads(raw)
            return cmd if isinstance(cmd, dict) and 'action' in cmd else None
        except json.JSONDecodeError:
            return None

    t = raw.lower()
    t = re.sub(r'^(?:hey\s+)?jeff\b[,.!]?\s*', '', t)
    t = re.sub(r'[!?.]+$', '', t).strip()
    if not t:
        return None

    if _has(t, r'\b(stop|halt|freeze|wait|stay|abort|cancel)\b'):
        return {'action': 'stop'}

    m = re.search(r'\b(?:follow)\s+(.+)$', t)
    if m:
        target = clean_target(m.group(1))
        return {'action': 'follow', 'target': 'person' if target in ('', 'me', 'us') else target}
    if _has(t, r'\bcome\s+(?:here|to me|back)\b'):
        return {'action': 'goto', 'target': 'person'}

    m = re.search(r'\b(?:go|drive|move|head|navigate|get)\s+(?:over\s+)?to\s+(.+)$', t) \
        or re.search(r'\b(?:find|look for|search for|approach)\s+(.+)$', t)
    if m:
        target = clean_target(m.group(1))
        if target:
            return {'action': 'goto', 'target': target}

    if _has(t, r'\b(explore|wander|roam|drive around|look around the room|patrol)\b'):
        return {'action': 'explore'}
    if _has(t, r'\b(scan|look around|check (?:the )?surroundings)\b'):
        return {'action': 'scan'}

    m = re.search(r'\blook\s+(?:(?:all the way|fully|full|to the)\s+)*(left|right|up|down|ahead|straight|forward|center|centre)\b', t)
    if m:
        where = m.group(1)
        pan, tilt = 90, 90
        if where == 'left':
            pan = 0 if _has(t, r'\b(full|fully|all the way)\b') else 30
        elif where == 'right':
            pan = 180 if _has(t, r'\b(full|fully|all the way)\b') else 150
        elif where == 'up':
            tilt = 120
        elif where == 'down':
            tilt = 60
        return {'action': 'look', 'pan': pan, 'tilt': tilt}

    if _has(t, r'\bturn\s+around\b') or _has(t, r'\babout face\b'):
        return {'action': 'turn', 'angle': 180}
    if _has(t, r'\b(turn|rotate|spin)\b'):
        angle = _angle_deg(t)
        if angle is None:
            angle = 360 if _has(t, r'\bspin\b') else DEFAULT_TURN_DEG
        if _has(t, r'\bright\b'):
            angle = -angle
        return {'action': 'turn', 'angle': angle}
    if _has(t, r'^(left|right)\b'):
        return {'action': 'turn', 'angle': DEFAULT_TURN_DEG if t.startswith('left') else -DEFAULT_TURN_DEG}

    if _has(t, r'\b(back(?:ward)?s?|reverse|back up)\b') and _has(t, r'\b(drive|go|move|back|reverse)\b'):
        dist = _distance_m(t) or DEFAULT_DRIVE_M
        return {'action': 'drive', 'distance': -abs(dist)}
    if _has(t, r'\b(forward|ahead|straight|drive|go|move)\b'):
        dist = _distance_m(t) or DEFAULT_DRIVE_M
        return {'action': 'drive', 'distance': abs(dist)}

    return None
