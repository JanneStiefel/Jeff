OLLAMA_MODEL = "qwen3.5:2b-q4_K_M"
OLLAMA_URL = "http://localhost:11434/api/generate"

WHISPER_MODEL = "tiny"
SAMPLE_RATE = 16000
VAD_THRESHOLD = 3000
VAD_SILENCE_SEC = 1.5
VAD_PRE_ROLL = 10

PIPER_MODEL = "en_GB-alan-medium.onnx"
SPEECH_SPEED = 0.7

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 9600

MIC_DEVICE = 0
SPEAKER_DEVICE = 0

CAMERA_INDEX = 0
CONTINUOUS_CAPTURE_INTERVAL = 5.0

MOVE_KEYWORDS = ["drive", "move", "go", "turn", "forward", "backward", "back", "spin", "stop"]

SYSTEM_PROMPT = open("jeff_system_prompt.txt").read()
