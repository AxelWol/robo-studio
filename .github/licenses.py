"""Prints the licences of all libraries built into the app.
Usage: python3 .github/licenses.py <Rust target>"""
import json, pathlib, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent / "robot-ide"
meta = json.loads(subprocess.run(
    ["cargo", "metadata", "--locked", "--format-version", "1", "--filter-platform", sys.argv[1]],
    cwd=ROOT, check=True, stdout=subprocess.PIPE).stdout)
used = {n["id"] for n in meta["resolve"]["nodes"]}

texts, plain = {}, []
for p in sorted(meta["packages"], key=lambda p: (p["name"], p["version"])):
    if p["id"] not in used or p["source"] is None:
        continue
    name, folder = f'{p["name"]} {p["version"]}', pathlib.Path(p["manifest_path"]).parent
    files = [f for f in sorted(folder.iterdir())
             if f.is_file() and any(k in f.name.upper() for k in ("LICEN", "COPYING", "NOTICE"))]
    if not files:
        plain.append(f'{name}: {p["license"]}, {p["repository"] or "https://crates.io/crates/" + p["name"]}')
    for f in files + sorted(folder.glob("fonts/*.txt")):
        text = "\n".join(line.rstrip() for line in f.read_text("utf-8", "replace").strip().splitlines())
        texts.setdefault(text, []).append(name if f.parent == folder else f"{name}, {f.stem}")

assert len(texts) > 10, "licence texts are missing"
print("Braccio Studio contains the following libraries and fonts.\n")
print("Published without a licence text of their own. The standard texts are included below:\n")
print("\n".join(plain))
for text, names in texts.items():
    print("\n" + "=" * 80 + "\n" + "\n".join(dict.fromkeys(names)) + "\n" + "-" * 80 + "\n" + text)
