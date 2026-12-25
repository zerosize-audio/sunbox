"""Collects the licenses of everything that is built into the plugins."""

import json
import pathlib
import re
import subprocess
import sys

meta = json.loads(
    subprocess.check_output(["cargo", "metadata", "--locked", "--format-version", "1"])
)
ours = set(meta["workspace_members"])
NAME = re.compile(r"(licen[cs]e|copying|notice|[ou]fl|copyright|hack-regular\.txt)", re.I)
SKIP = {".rs", ".toml", ".py", ".json", ".html"}
# Published without a license file, although MIT asks for its text: add it with their authors.
MIT = pathlib.Path("LICENSE-MIT").read_text("utf-8").split("\n\n", 2)[2].strip()
texts, bare = {}, []
for package in sorted(meta["packages"], key=lambda p: (p["name"], p["version"])):
    if package["id"] in ours:
        continue
    label = f"{package['name']} {package['version']} ({package['license'] or 'see below'})"
    folder = pathlib.Path(package["manifest_path"]).parent
    found = [f for f in sorted(folder.rglob("*")) if f.is_file() and NAME.search(f.name)]
    # The Audio Unit's wrapper brings the VST3 SDK, which is not built in.
    found = [f for f in found if f.suffix not in SKIP and "vst3sdk" not in f.parts]
    # A package within a workspace may leave its license at the root.
    if not found and folder.parent.parent.name not in ("src", "registry"):
        found = [f for f in sorted(folder.parent.iterdir()) if f.is_file() and NAME.search(f.name)]
    for file in found:
        text = file.read_text("utf-8", "replace").strip()
        texts.setdefault(text, []).append(label)
    if not found and "MIT" in (package["license"] or ""):
        authors = [re.sub(r"\s*<.*?>", "", a) for a in package["authors"]]
        holder = ", ".join(authors) or f"the {package['name']} authors"
        source = package["repository"] or ""
        text = f"MIT License\n\nCopyright (c) {holder}\n{source}".strip() + f"\n\n{MIT}"
        texts.setdefault(text, []).append(label)
    elif not found:
        bare.append(f"{label} {package['repository'] or ''}")

line = "\n" + "=" * 78 + "\n"
out = ["Sunbox is built with the packages below, under these licenses."]
out += ["\n".join(dict.fromkeys(names)) + "\n\n" + text for text, names in texts.items()]
out += ["These name their license, but come without its text:\n\n" + "\n".join(bare)]
pathlib.Path(sys.argv[1]).write_text(line.join(out) + "\n", "utf-8")
print(len(texts), "texts,", len(bare), "packages without one")
