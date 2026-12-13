"""Generate offline error voice cues (Gemini TTS, Puck, 24 kHz s16 mono) and append them to voice_cues.h.

Reads the API key from ~/.robo_secrets/robot_secrets.h (DIRECT_GEMINI_API_KEY). Never prints the key.
"""
import base64, json, re, struct, sys, urllib.request, urllib.error
from pathlib import Path

HDR = Path(__file__).resolve().parents[1] / "src" / "robot_main" / "voice_cues.h"
SECRETS = Path.home() / ".robo_secrets" / "robot_secrets.h"
MODELS = ["gemini-3.8-flash-lite-tts", "gemini-3.8-flash-tts",
          "gemini-3.1-flash-tts-preview", "gemini-2.5-flash-preview-tts"]
CUES = [
    ("NETFAIL", "Internet is not responding. Please try again in a moment."),
    ("GENERR", "Sorry, something went wrong. Please try again."),
    ("NOWORDS", "Seems like I am out of words right now, for what you said."),
]

key = re.search(r'DIRECT_GEMINI_API_KEY\s+"([^"]+)"', SECRETS.read_text()).group(1)


def synth(text):
    body = json.dumps({
        "contents": [{"parts": [{"text": text}]}],
        "generationConfig": {"responseModalities": ["AUDIO"], "speechConfig": {
            "voiceConfig": {"prebuiltVoiceConfig": {"voiceName": "Puck"}}}},
    }).encode()
    last = None
    for m in MODELS:
        url = f"https://generativelanguage.googleapis.com/v1beta/models/{m}:generateContent"
        req = urllib.request.Request(url, body, {"Content-Type": "application/json", "x-goog-api-key": key})
        try:
            with urllib.request.urlopen(req, timeout=60) as r:
                j = json.load(r)
            part = j["candidates"][0]["content"]["parts"][0]["inlineData"]
            print(f"  model={m} mime={part.get('mimeType')}")
            return base64.b64decode(part["data"])
        except Exception as e:  # try next model
            last = f"{m}: {type(e).__name__} {e}"
            print("  failed", last)
    raise SystemExit("all models failed: " + str(last))


src = HDR.read_text()
out = []
for name, text in CUES:
    if f"kCue{name.title()}Pcm" in src:
        print("skip existing", name)
        continue
    pcm = synth(text)
    if pcm[:4] == b"RIFF":  # defensive: strip WAV container if ever returned
        i = pcm.find(b"data")
        size = struct.unpack("<I", pcm[i + 4:i + 8])[0]
        pcm = pcm[i + 8:i + 8 + size]  # honour the data-chunk size: drops trailing LIST/INFO metadata
    n = len(pcm) // 2
    vals = list(__import__("struct").unpack("<%dh" % n, pcm[: n * 2]))
    print(f"{name}: {n} samples ({n/24000:.2f}s)")
    lines = []
    for i in range(0, n, 16):
        lines.append("    " + ", ".join(str(v) for v in vals[i:i + 16]) + ",")
    out.append(f"\n// \"{text}\"\nstatic constexpr size_t VOICE_CUE_{name}_SAMPLES = {n}U;\n"
               f"static const int16_t kCue{name.title()}Pcm[] PROGMEM = {{\n" + "\n".join(lines) + "\n};\n")
if out:
    with HDR.open("a", newline="\n") as f:
        f.write("".join(out))
print("UPDATED:", HDR, HDR.stat().st_size, "bytes")
