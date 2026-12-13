"""Analyse voice_cues.h arrays: leading RIFF header and trailing ASCII junk. Pass --fix to strip them in place."""
import re, struct, sys
from pathlib import Path

P = Path(__file__).resolve().parents[1] / "src" / "robot_main" / "voice_cues.h"
src = P.read_text()
pat = re.compile(r"static constexpr size_t (VOICE_CUE_\w+_SAMPLES) = (\d+)U;\nstatic const int16_t (kCue\w+Pcm)\[\] PROGMEM = \{\n(.*?)\n\};", re.S)


def printable_pair(v):
    b = struct.pack("<h", v)
    return all(0x20 <= c < 0x7f for c in b)


fix = "--fix" in sys.argv
out = src
for m in pat.finditer(src):
    cname, n, aname, body = m.group(1), int(m.group(2)), m.group(3), m.group(4)
    vals = [int(x) for x in body.replace("\n", " ").split(",") if x.strip()]
    assert len(vals) == n, (aname, len(vals), n)
    head = 0
    if struct.pack("<hh", vals[0], vals[1]) == b"RIFF":
        raw = struct.pack("<%dh" % len(vals), *vals)
        i = raw.find(b"data")
        head = (i + 8) // 2
    tail = 0
    while tail < len(vals) - head and printable_pair(vals[len(vals) - 1 - tail]):
        tail += 1
    print(f"{aname}: n={n} header_samples={head} trailing_ascii_samples={tail} -> clean={n-head-tail} ({(n-head-tail)/24000:.2f}s)")
    if fix and (head or tail >= 8):
        keep = vals[head:len(vals) - (tail if tail >= 8 else 0)]
        lines = ["    " + ", ".join(str(v) for v in keep[i:i + 16]) + "," for i in range(0, len(keep), 16)]
        new = (f"static constexpr size_t {cname} = {len(keep)}U;\nstatic const int16_t {aname}[] PROGMEM = {{\n"
               + "\n".join(lines) + "\n};")
        out = out.replace(m.group(0), new)
if fix:
    P.write_text(out, newline="\n") if False else P.write_bytes(out.encode())
    print("FIXED in place")
