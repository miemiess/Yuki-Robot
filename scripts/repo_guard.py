#!/usr/bin/env python3
"""Check repository governance invariants using only the Python standard library."""

from __future__ import annotations

import hashlib
import os
import re
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
TOP_LEVEL_DIRS = frozenset(
    {
        ".github",
        "benchmarks",
        "configs",
        "docs",
        "firmware",
        "hardware",
        "licenses",
        "planner",
        "scripts",
        "simulation",
        "tests",
    }
)
R41_DIR = Path("hardware/pcb/v2-midsize/2in1-R4.1")
R41_MANIFEST = R41_DIR / "SHA256SUMS.txt"
R41_ENTRY_COUNT = 25


def repository_files(root: Path):
    for current, directories, filenames in os.walk(root):
        directories[:] = sorted(name for name in directories if name != ".git")
        current_path = Path(current)
        for filename in sorted(filenames):
            if filename == ".git":
                continue
            yield current_path / filename


def relative(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix()


def check_top_level(root: Path) -> tuple[int, list[str]]:
    directories = sorted(
        path.name
        for path in root.iterdir()
        if path.name != ".git" and path.is_dir()
    )
    failures = [
        f"unexpected top-level directory: {name}/"
        for name in directories
        if name not in TOP_LEVEL_DIRS
    ]
    return len(directories), failures


def strip_markdown_code(text: str) -> str:
    text = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    output = []
    fence = None
    for line in text.splitlines():
        match = re.match(r"^\s{0,3}(`{3,}|~{3,})", line)
        if match:
            marker = match.group(1)
            if fence is None:
                fence = (marker[0], len(marker))
            elif marker[0] == fence[0] and len(marker) >= fence[1]:
                fence = None
            continue
        if fence is None:
            output.append(re.sub(r"(`+).*?\1", "", line))
        else:
            output.append("")
    return "\n".join(output)


def inline_link_destinations(text: str):
    cursor = 0
    while True:
        marker = text.find("](", cursor)
        if marker < 0:
            return
        start = marker + 2
        depth = 1
        escaped = False
        end = start
        while end < len(text):
            char = text[end]
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == "(":
                depth += 1
            elif char == ")":
                depth -= 1
                if depth == 0:
                    break
            end += 1
        if depth == 0:
            content = text[start:end].strip()
            if content.startswith("<"):
                close = content.find(">")
                if close >= 0:
                    destination = content[1:close]
                else:
                    destination = ""
            else:
                depth = 0
                escaped = False
                stop = len(content)
                for index, char in enumerate(content):
                    if escaped:
                        escaped = False
                    elif char == "\\":
                        escaped = True
                    elif char == "(":
                        depth += 1
                    elif char == ")" and depth:
                        depth -= 1
                    elif char.isspace() and depth == 0:
                        stop = index
                        break
                destination = content[:stop]
            if destination:
                yield destination, marker
            cursor = end + 1
        else:
            cursor = start


REFERENCE_DEFINITION = re.compile(
    r"^\s{0,3}\[([^\]]+)\]:\s*(?:<([^>]+)>|(\S+))",
    re.MULTILINE,
)
REFERENCE_USE = re.compile(r"(?<!!)\[([^\]\n]+)\](?:\s*\[([^\]\n]*)\])?")


def markdown_destinations(text: str):
    definitions = {}
    definition_lines = set()
    for match in REFERENCE_DEFINITION.finditer(text):
        label = " ".join(match.group(1).split()).casefold()
        definitions[label] = match.group(2) or match.group(3)
        definition_lines.add(text.count("\n", 0, match.start()))

    for destination, offset in inline_link_destinations(text):
        yield destination, text.count("\n", 0, offset) + 1

    for match in REFERENCE_USE.finditer(text):
        line = text.count("\n", 0, match.start())
        if line in definition_lines:
            continue
        following = match.end()
        while following < len(text) and text[following].isspace():
            following += 1
        if following < len(text) and text[following] == "(":
            continue
        label = match.group(2) if match.group(2) else match.group(1)
        key = " ".join(label.split()).casefold()
        if key in definitions:
            yield definitions[key], line + 1


def exact_path_exists(path: Path, root: Path) -> bool:
    try:
        parts = path.relative_to(root).parts
    except ValueError:
        return False
    current = root
    for part in parts:
        if not current.is_dir():
            return False
        try:
            current = next(child for child in current.iterdir() if child.name == part)
        except StopIteration:
            return False
    return current.exists()


def check_markdown_links(root: Path) -> tuple[int, list[str]]:
    markdown_files = [path for path in repository_files(root) if path.suffix.lower() == ".md"]
    failures = []
    checked = 0
    for source in markdown_files:
        try:
            text = strip_markdown_code(source.read_text(encoding="utf-8"))
        except (OSError, UnicodeError) as exc:
            failures.append(f"{relative(source, root)}: cannot read Markdown: {exc}")
            continue
        for destination, line in markdown_destinations(text):
            try:
                parsed = urlsplit(destination)
            except ValueError as exc:
                failures.append(f"{relative(source, root)}:{line}: malformed link: {destination} ({exc})")
                continue
            if parsed.scheme or parsed.netloc:
                continue
            target_path = unquote(parsed.path)
            target = (source.parent / target_path).resolve() if target_path else source.resolve()
            checked += 1
            if not exact_path_exists(target, root):
                failures.append(
                    f"{relative(source, root)}:{line}: broken relative link: {destination}"
                )
    return checked, failures


def scan_text(path: Path) -> str | None:
    try:
        data = path.read_bytes()
    except OSError:
        raise
    if b"\0" in data:
        return None
    return data.decode("utf-8", errors="replace")


def privacy_patterns():
    home_roots = ("Users", "home", "root", "tmp", "mnt", "Volumes", "workspace", "workspaces")
    return (
        (
            "historical repository-name marker",
            re.compile(re.escape("mmy" + "-Robot"), re.IGNORECASE),
        ),
        ("Windows absolute path", re.compile(r"\b[A-Z]:[\\/]")),
        (
            "Unix local absolute path",
            re.compile(
                r"(?<![A-Za-z0-9+/_-])/(?:"
                + "|".join(home_roots)
                + r")/[^/\s\"'<>|]+",
                re.IGNORECASE,
            ),
        ),
        ("local file URL", re.compile("file:" + "//" + "/", re.IGNORECASE)),
        (
            "AWS access key",
            re.compile(r"\b(?:AKIA|ASIA)[A-Z0-9]{16}\b"),
        ),
        (
            "GitHub access token",
            re.compile(r"\bgh[pousr]_[A-Za-z0-9]{30,}\b|\bgithub_pat_[A-Za-z0-9_]{40,}\b"),
        ),
        (
            "Slack access token",
            re.compile(r"\bxox[baprs]-[A-Za-z0-9-]{20,}\b"),
        ),
        (
            "GitLab access token",
            re.compile(r"\bglpat-[A-Za-z0-9_-]{20,}\b"),
        ),
        (
            "Stripe secret key",
            re.compile(r"\b(?:sk|rk)_(?:live|test)_[A-Za-z0-9]{16,}\b"),
        ),
        (
            "Google API key",
            re.compile(r"\bAIza[0-9A-Za-z_-]{35}\b"),
        ),
        (
            "PEM private key",
            re.compile(r"-----BEGIN [A-Z0-9 ]*" + "PRIVATE" + r" KEY-----"),
        ),
        (
            "credential-like assignment",
            re.compile(
                r"""(?i)\b(?:aws[_-]?secret[_-]?access[_-]?key|private[_-]?key|api[_-]?key|"""
                r"""access[_-]?token|client[_-]?secret|password|passwd|secret|token)"""
                r"""\s*[:=]\s*["']?[A-Za-z0-9_+/=-]{24,}["']?"""
            ),
        ),
    )


def check_privacy(root: Path) -> tuple[int, list[str]]:
    patterns = privacy_patterns()
    checked = 0
    failures = []
    for path in repository_files(root):
        try:
            text = scan_text(path)
        except OSError as exc:
            failures.append(f"{relative(path, root)}: cannot read for privacy scan: {exc}")
            continue
        if text is None:
            continue
        checked += 1
        for label, pattern in patterns:
            match = pattern.search(text)
            if match:
                failures.append(f"{relative(path, root)}: possible {label} at character {match.start()}")
    return checked, failures


CSS_EXTERNAL = re.compile(
    r"""(?:url\(\s*|@import\s+)["']?((?:https?:)?//[^"')\s;]+)""", re.IGNORECASE
)


class AssetReferenceParser(HTMLParser):
    RESOURCE_ATTRIBUTES = {
        "script": ("src",),
        "link": ("href",),
        "img": ("src",),
        "iframe": ("src",),
        "source": ("src",),
        "video": ("src", "poster"),
        "audio": ("src",),
        "track": ("src",),
        "embed": ("src",),
        "object": ("data",),
        "use": ("href", "xlink:href"),
        "image": ("href", "xlink:href"),
    }

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.external = []

    def handle_starttag(self, tag, attrs):
        values = dict(attrs)
        for attribute in self.RESOURCE_ATTRIBUTES.get(tag.lower(), ()):
            value = values.get(attribute)
            if not value:
                continue
            parsed = urlsplit(value.strip())
            if parsed.scheme.lower() in {"http", "https"} or (
                not parsed.scheme and parsed.netloc
            ):
                self.external.append(value.strip())


def check_simulation_assets(root: Path) -> tuple[int, list[str]]:
    folder = root / "simulation"
    pages = sorted(folder.glob("*.html"))
    failures = [
        f"simulation/{name}: missing page"
        for name in ("index.html", "dashboard.html")
        if folder / name not in pages
    ]
    # SVG and CSS files can pull in external resources of their own.
    assets = sorted(p for p in folder.rglob("*") if p.suffix.lower() in {".svg", ".css"})
    for source in pages + assets:
        try:
            text = source.read_text(encoding="utf-8")
            parser = AssetReferenceParser()
            parser.feed(text)
            parser.close()
        except (OSError, UnicodeError, ValueError) as exc:
            failures.append(f"{relative(source, root)}: cannot inspect external assets: {exc}")
            continue
        failures.extend(
            f"{relative(source, root)}: external HTTP(S) asset: {url}"
            for url in parser.external + CSS_EXTERNAL.findall(text)
        )
    return len(pages) + len(assets), failures


def check_r41_checksums(root: Path) -> tuple[int, list[str]]:
    manifest = root / R41_MANIFEST
    failures = []
    try:
        lines = manifest.read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeError) as exc:
        return 0, [f"{R41_MANIFEST.as_posix()}: cannot read SHA-256 manifest: {exc}"]

    entries = []
    for line_number, line in enumerate(lines, 1):
        if not line.strip():
            continue
        match = re.fullmatch(r"([0-9a-fA-F]{64})\s+[* ]?(.+?)\s*", line)
        if not match:
            failures.append(
                f"{R41_MANIFEST.as_posix()}:{line_number}: invalid SHA-256 manifest entry"
            )
            continue
        digest, filename = match.groups()
        entries.append((digest.lower(), filename))

    if len(entries) != R41_ENTRY_COUNT:
        failures.append(
            f"{R41_MANIFEST.as_posix()}: expected {R41_ENTRY_COUNT} entries, found {len(entries)}"
        )
    seen = set()
    base = (root / R41_DIR).resolve()
    for expected, filename in entries:
        relative_name = Path(filename)
        candidate = (base / relative_name).resolve()
        try:
            candidate.relative_to(base)
        except ValueError:
            failures.append(f"{R41_MANIFEST.as_posix()}: path escapes R4.1 directory: {filename}")
            continue
        if filename in seen:
            failures.append(f"{R41_MANIFEST.as_posix()}: duplicate entry: {filename}")
            continue
        seen.add(filename)
        if not candidate.is_file():
            failures.append(f"{R41_DIR.as_posix()}/{filename}: missing from working tree")
            continue
        digest = hashlib.sha256()
        try:
            with candidate.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(block)
        except OSError as exc:
            failures.append(f"{R41_DIR.as_posix()}/{filename}: cannot hash file: {exc}")
            continue
        actual = digest.hexdigest()
        if actual != expected:
            failures.append(
                f"{R41_DIR.as_posix()}/{filename}: SHA-256 mismatch "
                f"(expected {expected}, got {actual})"
            )
    return len(entries), failures


def main() -> int:
    checks = (
        ("top-level directories", check_top_level),
        ("Markdown relative links", check_markdown_links),
        ("privacy patterns", check_privacy),
        ("simulation external assets", check_simulation_assets),
        ("R4.1 SHA-256 manifest", check_r41_checksums),
    )
    results = []
    failures = []
    for label, check in checks:
        try:
            count, issues = check(ROOT)
        except OSError as exc:
            count, issues = 0, [f"{label}: filesystem error: {exc}"]
        results.append((label, count))
        failures.extend(issues)

    if failures:
        print("Repository guard failed:", file=sys.stderr)
        for failure in failures:
            print(f"  - {failure}", file=sys.stderr)
        return 1

    print("Repository guard passed:")
    for label, count in results:
        print(f"  - {label}: {count} checked")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
