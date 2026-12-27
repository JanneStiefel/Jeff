import requests
import json
import atexit
from config import OLLAMA_MODEL, OLLAMA_URL, SYSTEM_PROMPT

def unload_ollama():
    requests.post(OLLAMA_URL, json={"model": OLLAMA_MODEL, "keep_alive": 0})

atexit.register(unload_ollama)

def stream_ollama(prompt, image_b64=None):
    payload = {
        "model": OLLAMA_MODEL,
        "system": SYSTEM_PROMPT,
        "prompt": prompt + " /no_think",
        "stream": True,
        "options": {"num_predict": 200},
        "think": False,
        "keep_alive": -1,
    }
    if image_b64:
        payload["images"] = [image_b64]
    resp = requests.post(OLLAMA_URL, json=payload, stream=True)
    for line in resp.iter_lines():
        if line:
            token = json.loads(line).get("response", "")
            yield token

def parse_command(text):
    if "[CMD:" in text:
        start = text.index("[CMD:")
        end = text.index("]", start)
        cmd = text[start+5:end]
        clean = text[:start].strip()
        return clean, cmd
    if "CMD:" in text:
        start = text.index("CMD:")
        rest = text[start+4:]
        cmd = rest.split("\n")[0].strip()
        clean = text[:start].strip()
        return clean, cmd
    return text, None
