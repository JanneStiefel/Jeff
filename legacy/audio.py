import sounddevice as sd
import numpy as np
import wave
import tempfile
import threading
import queue
from faster_whisper import WhisperModel
from piper.voice import PiperVoice, SynthesisConfig
from config import (WHISPER_MODEL, SAMPLE_RATE, VAD_THRESHOLD, VAD_SILENCE_SEC,
                    VAD_PRE_ROLL, MIC_DEVICE, SPEAKER_DEVICE, PIPER_MODEL, SPEECH_SPEED)

whisper = WhisperModel(WHISPER_MODEL, device="cpu", compute_type="float32")
tts_voice = PiperVoice.load(PIPER_MODEL)

speech_queue = queue.Queue()

def _speech_worker():
    while True:
        text = speech_queue.get()
        if text is None:
            break
        audio_chunks = []
        for chunk in tts_voice.synthesize(text, SynthesisConfig(length_scale=SPEECH_SPEED)):
            audio_int16 = (chunk.audio_float_array * 32767).astype(np.int16)
            audio_chunks.append(audio_int16)
        if audio_chunks:
            audio_array = np.concatenate(audio_chunks)
            src_rate = tts_voice.config.sample_rate
            if src_rate != SAMPLE_RATE:
                target_len = int(len(audio_array) * SAMPLE_RATE / src_rate)
                audio_array = np.interp(
                    np.linspace(0, len(audio_array) - 1, target_len),
                    np.arange(len(audio_array)),
                    audio_array
                ).astype(np.int16)
            sd.play(audio_array, samplerate=SAMPLE_RATE, device=SPEAKER_DEVICE)
            sd.wait()
        speech_queue.task_done()

speech_thread = threading.Thread(target=_speech_worker, daemon=True)
speech_thread.start()

def speak(text):
    speech_queue.put(text)

def record_audio():
    print("Listening...")
    CHUNK = 1024
    silence_chunks = int(VAD_SILENCE_SEC * SAMPLE_RATE / CHUNK)
    pre_roll = []
    frames = []
    recording = False
    silent_count = 0

    with sd.InputStream(samplerate=SAMPLE_RATE, channels=1, dtype="int16", device=MIC_DEVICE) as stream:
        while True:
            data, _ = stream.read(CHUNK)
            chunk = data.copy()
            rms = np.sqrt(np.mean(chunk.astype(np.float32) ** 2))

            if not recording:
                pre_roll.append(chunk)
                if len(pre_roll) > VAD_PRE_ROLL:
                    pre_roll.pop(0)
                if rms > VAD_THRESHOLD:
                    print("Recording...")
                    recording = True
                    frames = list(pre_roll)
                    silent_count = 0
            else:
                frames.append(chunk)
                if rms < VAD_THRESHOLD:
                    silent_count += 1
                    if silent_count >= silence_chunks:
                        print("Recording done.")
                        break
                else:
                    silent_count = 0

    return np.concatenate(frames, axis=0)

def transcribe(audio):
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        with wave.open(f.name, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(SAMPLE_RATE)
            wf.writeframes(audio.tobytes())
        segments, _ = whisper.transcribe(f.name)
        return " ".join(seg.text for seg in segments).strip()
