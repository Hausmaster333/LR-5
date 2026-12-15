"""Verify exact initial migration. No third-party dependencies."""
from pathlib import Path
import hashlib, json, re
ROOT = Path(__file__).resolve().parent.parent
M = json.loads((ROOT / "history/migration_manifest.json").read_text(encoding="utf-8"))

def sha(data): return hashlib.sha256(data).hexdigest()

def read(path): return (ROOT / path).read_bytes()

def check(condition, message):
    if not condition: raise AssertionError(message)

for a in M["archives"]:
    data = read(a["path"])
    check(len(data) == a["bytes"] and sha(data) == a["sha256"], a["path"])
print(f"Archives: {len(M['archives'])} verified")
for key, s in M["sources"].items():
    original = read(s["archive"])
    source_lines = original.splitlines(keepends=True)
    cursor = 1
    chunks = []
    source_blocks = sorted((b for b in M["blocks"] if b["source"] == key), key=lambda b: b["start"])
    for b in source_blocks:
        check(b["start"] == cursor, "Gap or overlap: " + b["id"])
        content = read(b["destination"])
        start = ("<!-- NEXUS_SOURCE_BEGIN " + b["id"] + " -->\n").encode()
        end = ("<!-- NEXUS_SOURCE_END " + b["id"] + " -->\n").encode()
        check(content.count(start) == content.count(end) == 1, "Marker count: " + b["id"])
        data = content.split(start, 1)[1].split(end, 1)[0]
        check(data == b"".join(source_lines[b["start"]-1:b["end"]]), "Changed block: " + b["id"])
        check(len(data) == b["bytes"] and sha(data) == b["sha256"], "Digest: " + b["id"])
        chunks.append(data)
        cursor = b["end"] + 1
    combined = b"".join(chunks)
    check(cursor == len(source_lines) + 1, "Unmapped tail: " + key)
    check(combined == original and len(combined) == s["bytes"] and sha(combined) == s["sha256"], "Reconstruction: " + key)
    check(len(source_lines) == s["lines"], "Line count: " + key)
    print(f"{s['filename']}: {len(source_lines)} lines, {len(combined)} bytes, {len(source_blocks)} blocks, SHA-256 MATCH")
# Reject unregistered or duplicated marker blocks in working Markdown.
expected = sorted(b["id"] for b in M["blocks"])
seen_begin, seen_end = [], []
for p in ROOT.rglob("*.md"):
    if "originals" in p.relative_to(ROOT).parts: continue
    text = p.read_bytes()
    seen_begin.extend(x.decode() for x in re.findall(rb"^<!-- NEXUS_SOURCE_BEGIN ([TD]-[0-9]+-[0-9]+) -->$", text, re.M))
    seen_end.extend(x.decode() for x in re.findall(rb"^<!-- NEXUS_SOURCE_END ([TD]-[0-9]+-[0-9]+) -->$", text, re.M))
check(sorted(seen_begin) == expected and sorted(seen_end) == expected, "Unexpected or duplicated source markers")
pdf = M["teacher_pdf"]
check(read(pdf["path"]) == read(pdf["original"]) and sha(read(pdf["path"])) == pdf["sha256"], "Teacher PDF changed")
print("Teacher PDF: byte-identical")
print(f"All {len(expected)} blocks covered exactly once; PASS")
