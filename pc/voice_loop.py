"""Voice loop for Robert: hands-free speech in, Claude replies, spoken out on the PC.

Session 7:
- Wake word: start with "Robert" or "Hey Robert". "Robert, what time is it?" works
  in one go; saying just "Robert" gives a beep and then it listens for the question.
- It stops listening by itself when you stop talking (Silero voice detection).
- For a few seconds after each reply you can carry on without the wake word.
- Interrupt it mid-sentence by saying "Robert" or "stop" while it is talking.
- Replies stream from Claude and each sentence is spoken with Piper (a local
  neural voice) as soon as it is complete.

One-time setup for Piper, from robot/pc with the venv active:
    pip install piper-tts
    python -m piper_tts.download_voices en_GB-northern_english_male-medium --download-dir models/piper

Run from robot/pc with the venv active:
    python voice_loop.py
Press Ctrl+C to quit.

Laptop speakers: the mic hears Robert's own voice, so while he is talking only
"Robert" or "stop" interrupts him. Headphones avoid this completely.
"""

import queue
import re
import threading
import time
from pathlib import Path

import anthropic
import numpy as np
import sounddevice as sd
from faster_whisper import WhisperModel
from faster_whisper.vad import get_vad_model

CLAUDE_MODEL = "claude-haiku-5-5"
WHISPER_MODEL = "base.en"   # small.en is slower but more accurate
SAMPLE_RATE = 16000         # Whisper and the voice detector expect 16 kHz audio
MIC_DEVICE = None           # None = Windows default mic. Or a number from `python -m sounddevice`
MAX_HISTORY = 20            # messages of conversation kept for context

ACCENT = "none"             # "none", "russian-light", "russian", "french", "german" or "czech"
ACCENT_STRENGTH = 1         # russian-light only: 1 = subtle, 2 = medium, 3 = strong
PIPER_VOICE = "en_GB-northern_english_male-medium"   # used when ACCENT is "none"
PIPER_SPEAKER = None        # only for voices with several speakers, e.g. en_GB-semaine-medium: 1 = Spike, 2 = Obadiah
# Other male voices to try: en_GB-alan-medium (standard English), en_GB-semaine-medium
# (set PIPER_SPEAKER to 1 or 2), en_US-ryan-high (American, very clear).
# A missing voice is downloaded automatically the first time (about 60 MB each).

# Accents. "russian-light" is the English voice with a few Russian sounds swapped in
# (rolled r, throaty h, and more at higher strengths). The others are a foreign-language
# voice reading English pronunciation: understandable English with that voice's accent.
# Other ideas: pl_PL-darkman-medium (Polish), uk_UA-ukrainian_tts-medium (Ukrainian),
# it_IT-riccardo-x_low (Italian). Format: accent: (voice, English pronunciation used).
ACCENT_VOICES = {
    "russian": ("ru_RU-dmitri-medium", "en-us"),   # American pronunciation is clearer with this voice
    "french": ("fr_FR-tom-medium", "en-gb-x-rp"),
    "german": ("de_DE-thorsten-medium", "en-gb-x-rp"),
    "czech": ("cs_CZ-jirka-medium", "en-gb-x-rp"),
}
# Sound swaps for russian-light, in IPA, added level by level.
RUSSIAN_LIGHT = [
    {"ɹ": "r", "h": "x"},              # 1: rolled r, h like the ch in "loch"
    {"ɪ": "i", "æ": "ɛ"},              # 2: "sit" towards "seat", "map" towards "mep"
    {"w": "v", "θ": "s", "ð": "z"},    # 3: "we" as "ve", "think" as "sink", "the" as "ze"
]
PIPER_DIR = Path(__file__).parent / "models" / "piper"   # models/ is git-ignored
PIPER_SPEED = 1.0           # below 1 speaks faster, above 1 slower

# Listening settings
FRAME = 512                 # samples per voice-detector step (32 ms at 16 kHz)
VAD_START = 0.5             # speech probability that counts as talking
VAD_STOP = 0.35             # below this counts as silence
START_FRAMES = 3            # about 0.1 s of speech before an utterance starts
END_SILENCE_S = 0.8         # this much silence ends an utterance
PRE_ROLL_S = 0.3            # audio kept from just before speech started
MAX_UTTERANCE_S = 15
MIN_UTTERANCE_S = 0.3
FOLLOW_UP_S = 15            # after a reply or a beep, talk without the wake word for this long

WAKE = re.compile(r"^\W*(?:(?:hey|hi|ok|okay|oi)\W+)?robert\b\W*", re.IGNORECASE)
WAKE_ANYWHERE = re.compile(r"\brobert\b", re.IGNORECASE)
STOP = re.compile(r"^\W*(?:stop|quiet|be quiet|shut up|hang on|hold on|wait)\b", re.IGNORECASE)

# A sentence ends at . ! or ? followed by a space.
SENTENCE_END = re.compile(r"(?<=[.!?])\s+")

SYSTEM_PROMPT = """You are Robert, the voice of a small home robot that Doug is building in the UK.
Right now you are only a voice running on his PC: you have no body, wheels, arm or camera yet,
so never claim to see or move anything.
Be friendly and helpful.
Your replies are spoken aloud, so keep them short and conversational: one to three sentences,
no lists, no markdown, no emojis, and spell out symbols and units as words.
Never say your own name, because hearing it makes you interrupt yourself."""


class StreamingVAD:
    """Silero voice detector, fed one 32 ms frame at a time. Returns speech probability 0 to 1."""

    def __init__(self) -> None:
        self.session = get_vad_model().session
        self.reset()

    def reset(self) -> None:
        self.h = np.zeros((1, 1, 128), dtype=np.float32)
        self.c = np.zeros((1, 1, 128), dtype=np.float32)
        self.context = np.zeros(64, dtype=np.float32)

    def __call__(self, frame: np.ndarray) -> float:
        x = np.concatenate([self.context, frame]).astype(np.float32).reshape(1, -1)
        out, self.h, self.c = self.session.run(None, {"input": x, "h": self.h, "c": self.c})
        self.context = frame[-64:]
        return float(np.asarray(out).reshape(-1)[0])


class Listener:
    """Mic always on. Cuts the audio into utterances (speech followed by silence).

    Like a PLC task with a small state machine: IDLE -> SPEAKING -> back to IDLE,
    one 32 ms scan per frame. Finished utterances go into self.utterances as
    (start_time, audio).
    """

    def __init__(self) -> None:
        self.vad = StreamingVAD()
        self.frames: queue.Queue = queue.Queue()
        self.utterances: queue.Queue = queue.Queue()
        threading.Thread(target=self._loop, daemon=True).start()

    def start(self) -> None:
        def callback(indata, frames, time_info, status):
            self.frames.put(indata[:, 0].copy())

        self.stream = sd.InputStream(samplerate=SAMPLE_RATE, channels=1, dtype="float32",
                                     blocksize=FRAME, device=MIC_DEVICE, callback=callback)
        self.stream.start()

    def _loop(self) -> None:
        pre_roll_len = int(PRE_ROLL_S * SAMPLE_RATE / FRAME)
        end_len = int(END_SILENCE_S * SAMPLE_RATE / FRAME)
        max_len = int(MAX_UTTERANCE_S * SAMPLE_RATE / FRAME)
        recent: list = []
        utterance: list = []
        speech_run = 0
        silence_run = 0
        started_at = 0.0
        while True:
            frame = self.frames.get()
            if len(frame) != FRAME:
                continue
            prob = self.vad(frame)
            if not utterance:
                recent = (recent + [frame])[-(pre_roll_len + START_FRAMES):]
                speech_run = speech_run + 1 if prob >= VAD_START else 0
                if speech_run >= START_FRAMES:
                    utterance = list(recent)
                    started_at = time.perf_counter() - START_FRAMES * FRAME / SAMPLE_RATE  # speech onset
                    silence_run = 0
                continue
            utterance.append(frame)
            silence_run = silence_run + 1 if prob < VAD_STOP else 0
            if silence_run >= end_len or len(utterance) >= max_len:
                audio = np.concatenate(utterance[:len(utterance) - silence_run + 3])
                if len(audio) >= MIN_UTTERANCE_S * SAMPLE_RATE:
                    self.utterances.put((started_at, audio))
                utterance, recent, speech_run = [], [], 0


class PiperSpeaker:
    """Speaks sentences in order while later ones are still being written.

    Two background threads joined by FIFOs: the synth thread turns each sentence
    into audio, the player thread plays it. stop() cuts it off mid-sentence.
    """

    def __init__(self) -> None:
        from piper_tts import PiperVoice, SynthesisConfig

        name, pronunciation = ACCENT_VOICES.get(ACCENT, (PIPER_VOICE, None))
        model = PIPER_DIR / f"{name}.onnx"
        if not model.exists():
            from piper_tts.download_voices import download_voice
            print(f"Downloading voice {name} (one time only)...")
            PIPER_DIR.mkdir(parents=True, exist_ok=True)
            download_voice(name, PIPER_DIR)
        self.voice = PiperVoice.load(str(model))
        if pronunciation:
            # English pronunciation with the foreign voice: English words, foreign accent.
            self.voice.config.espeak_voice = pronunciation
        if ACCENT == "russian-light":
            swaps: dict = {}
            for level in RUSSIAN_LIGHT[:ACCENT_STRENGTH]:
                swaps.update(level)
            english = self.voice.phonemize
            self.voice.phonemize = lambda text: [[swaps.get(p, p) for p in sentence]
                                                 for sentence in english(text)]
        self.config = SynthesisConfig(length_scale=PIPER_SPEED, speaker_id=PIPER_SPEAKER)
        self.sentences: queue.Queue = queue.Queue()
        self.audio: queue.Queue = queue.Queue()
        self.generation = 0          # bumped by stop(), so stale sentences are skipped
        self.playing = False
        self.last_sound_end = 0.0    # when Robert last stopped making noise
        self.first_audio_at = None
        threading.Thread(target=self._synth_loop, daemon=True).start()
        threading.Thread(target=self._play_loop, daemon=True).start()

    def say(self, sentence: str) -> None:
        sentence = sentence.strip()
        if sentence:
            self.sentences.put((self.generation, sentence))

    def busy(self) -> bool:
        return self.playing or self.sentences.unfinished_tasks > 0 or self.audio.unfinished_tasks > 0

    def stop(self) -> None:
        self.generation += 1
        sd.stop()

    def beep(self) -> None:
        t = np.arange(int(0.12 * 22050)) / 22050
        tone = 0.3 * np.sin(2 * np.pi * 880 * t) * np.hanning(len(t))
        self.audio.put((self.generation, tone.astype(np.float32), 22050))

    def _synth_loop(self) -> None:
        while True:
            gen, sentence = self.sentences.get()
            try:
                if gen == self.generation:
                    chunks = list(self.voice.synthesize(sentence, syn_config=self.config))
                    if chunks and gen == self.generation:
                        samples = np.concatenate([c.audio_float_array for c in chunks])
                        self.audio.put((gen, samples, chunks[0].sample_rate))
            except Exception as err:  # keep talking even if one sentence fails
                print(f"  (voice error: {err})")
            finally:
                self.sentences.task_done()

    def _play_loop(self) -> None:
        while True:
            gen, samples, rate = self.audio.get()
            try:
                if gen == self.generation:
                    self.playing = True
                    if self.first_audio_at is None:
                        self.first_audio_at = time.perf_counter()
                    sd.play(samples, rate)
                    sd.wait()
            finally:
                self.playing = False
                self.last_sound_end = time.perf_counter()
                self.audio.task_done()


def transcribe(model: WhisperModel, audio: np.ndarray) -> str:
    segments, _ = model.transcribe(audio, language="en", beam_size=1, vad_filter=True,
                                   hotwords="Robert")
    return " ".join(seg.text.strip() for seg in segments).strip()


def stream_reply(client: anthropic.Anthropic, history: list, speaker: PiperSpeaker,
                 cancel: threading.Event, result: dict) -> None:
    """Stream Claude's reply into the speaker sentence by sentence. Runs in its own thread."""
    reply = ""
    pending = ""
    try:
        with client.messages.stream(model=CLAUDE_MODEL, max_tokens=300,
                                    system=SYSTEM_PROMPT, messages=history) as stream:
            for text in stream.text_stream:
                if cancel.is_set():
                    break
                reply += text
                pending += text
                parts = SENTENCE_END.split(pending)
                for sentence in parts[:-1]:
                    speaker.say(sentence)
                pending = parts[-1]
        if not cancel.is_set() and pending.strip():
            speaker.say(pending)
    except anthropic.APIError as err:
        result["error"] = str(err)
    result["reply"] = reply.strip()


def main() -> None:
    print("Loading speech model (the first run downloads it, about 150 MB)...")
    whisper = WhisperModel(WHISPER_MODEL, device="cpu", compute_type="int8")
    client = anthropic.Anthropic()  # reads ANTHROPIC_API_KEY from the environment
    print("Loading Piper voice...")
    speaker = PiperSpeaker()
    listener = Listener()
    listener.start()
    history: list = []
    awake_until = 0.0
    next_command = None   # text carried over from an interruption

    print('\nReady. Say "Robert" or "Hey Robert", then your question. Ctrl+C to quit.\n')

    try:
        while True:
            # 1. Get a command: either carried over from an interruption, or heard now.
            if next_command:
                user_text, next_command = next_command, None
            else:
                started_at, audio = listener.utterances.get()
                text = transcribe(whisper, audio)
                if not text:
                    continue
                # Anything that started while Robert was making noise is probably his own
                # voice coming back through the mic, so it needs the wake word.
                echo_risk = started_at < speaker.last_sound_end + 0.3
                woke = WAKE.match(text)
                now = time.perf_counter()
                if woke:
                    user_text = text[woke.end():].strip()
                elif now < awake_until and not echo_risk:
                    user_text = text
                else:
                    # Not for Robert. Say why, to help tune the settings.
                    if echo_risk:
                        why = "started while Robert was talking"
                    elif awake_until and now - awake_until < 60:
                        why = f"follow-up window ended {now - awake_until:.0f} s ago"
                    else:
                        why = "no wake word"
                    print(f"  (ignored \"{text}\": {why})")
                    continue
                if not re.search(r"[a-z0-9]", user_text, re.IGNORECASE):
                    print("  (listening)")
                    speaker.beep()
                    awake_until = time.perf_counter() + FOLLOW_UP_S
                    continue

            print(f"  You: {user_text}")
            history.append({"role": "user", "content": user_text})

            # 2. Reply, while listening for an interruption.
            cancel = threading.Event()
            result: dict = {}
            asked_at = time.perf_counter()
            speaker.first_audio_at = None
            worker = threading.Thread(target=stream_reply,
                                      args=(client, history, speaker, cancel, result))
            worker.start()
            interrupted = False
            while worker.is_alive() or speaker.busy():
                try:
                    _, audio = listener.utterances.get(timeout=0.1)
                except queue.Empty:
                    continue
                heard = transcribe(whisper, audio)
                if heard and (WAKE_ANYWHERE.search(heard) or STOP.match(heard)):
                    cancel.set()
                    speaker.stop()
                    interrupted = True
                    rest = WAKE.match(heard)
                    leftover = heard[rest.end():].strip() if rest else ""
                    if re.search(r"[a-z0-9]", leftover, re.IGNORECASE) and not STOP.match(leftover):
                        next_command = leftover
                    print(f"  (interrupted: {heard})")
                    break
            worker.join()

            reply = result.get("reply", "")
            if "error" in result:
                print(f"  Claude error: {result['error']}")
                history.pop()
                continue
            if interrupted:
                reply = (reply + " [interrupted]").strip()
            history.append({"role": "assistant", "content": reply or "[interrupted]"})
            history = history[-MAX_HISTORY:]
            if history and history[0]["role"] != "user":
                history = history[1:]

            print(f"  Robert: {reply}")
            if interrupted and not next_command:
                speaker.beep()  # he stopped; beep to show he is listening
            if speaker.first_audio_at is not None and not interrupted:
                print(f"  (started speaking {speaker.first_audio_at - asked_at:.1f} s after asking Claude)")
            awake_until = time.perf_counter() + FOLLOW_UP_S
    except KeyboardInterrupt:
        pass
    speaker.stop()
    print("Bye!")


if __name__ == "__main__":
    main()
