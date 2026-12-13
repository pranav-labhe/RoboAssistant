"""List Gemini text models available to the configured key, and probe each with the Interactions API (text only)."""
import re, json, urllib.request, urllib.error, pathlib

k = re.search(r'DIRECT_GEMINI_API_KEY\s+"([^"]+)"', (pathlib.Path.home() / ".robo_secrets" / "robot_secrets.h").read_text()).group(1)
H = {"x-goog-api-key": k, "Content-Type": "application/json"}
r = urllib.request.Request("https://generativelanguage.googleapis.com/v1beta/models?pageSize=200", headers=H)
j = json.load(urllib.request.urlopen(r, timeout=30))
names = []
for m in j["models"]:
    n = m["name"].split("/")[-1]
    if n.startswith("gemini") and "generateContent" in m.get("supportedGenerationMethods", []) and not any(
            x in n for x in ("tts", "image", "embedding", "live", "audio", "robotics", "computer", "veo", "imagen", "native")):
        names.append(n)
print("candidates:", names)
for n in names:
    body = json.dumps({"model": n, "input": [{"type": "text", "text": "Say hi in two words."}],
                       "generation_config": {"max_output_tokens": 20}}).encode()
    req = urllib.request.Request("https://generativelanguage.googleapis.com/v1beta/interactions", body, H)
    try:
        with urllib.request.urlopen(req, timeout=40) as resp:
            print(n, "->", resp.status)
    except urllib.error.HTTPError as e:
        print(n, "->", e.code, e.read()[:100].decode("utf-8", "replace").replace("\n", " "))
    except Exception as e:
        print(n, "-> ERR", type(e).__name__)
