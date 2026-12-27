import re
from config import MOVE_KEYWORDS

def is_movement_request(text):
    lower = text.lower()
    return any(kw in lower for kw in MOVE_KEYWORDS)

def parse_movement_command(text):
    """Convert natural language movement text to an Arduino command string, or return None."""
    lower = text.lower().strip()

    if re.search(r'\b(stop|halt|freeze)\b', lower):
        return "stop"

    deg_match = re.search(r'(\d+)\s*deg', lower)
    degrees = int(deg_match.group(1)) if deg_match else 30

    dur_match = re.search(r'(\d+(?:\.\d+)?)\s*s(?:ec)?', lower)
    duration_ms = int(float(dur_match.group(1)) * 1000) if dur_match else 600

    if re.search(r'\b(turn|spin|rotate)\b', lower) and re.search(r'\bleft\b', lower):
        spin_deg = 180 if 'spin' in lower and not deg_match else degrees
        return f"turnx -1 {spin_deg}"

    if re.search(r'\b(turn|spin|rotate)\b', lower) and re.search(r'\bright\b', lower):
        spin_deg = 180 if 'spin' in lower and not deg_match else degrees
        return f"turnx 1 {spin_deg}"

    if re.search(r'\b(turn|rotate)\b', lower) and deg_match:
        return f"turnx 1 {degrees}"

    if re.search(r'\bdrive\s+forward\b', lower):
        return f"drive_timed {duration_ms} 150"
    if re.search(r'\bdrive\s+back(?:ward)?\b', lower):
        return f"drive_timed {duration_ms} -150"

    if re.search(r'\b(back(?:ward)?s?|reverse)\b', lower):
        return f"drive_timed {duration_ms} -150"

    if re.search(r'\b(forward|ahead|straight|drive|go|move)\b', lower):
        return f"drive_timed {duration_ms} 150"

    return None
