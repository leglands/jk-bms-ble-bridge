#!/usr/bin/env python3
import pathlib
import re
import subprocess
import sys

PATTERNS = [
    ("github-token", re.compile(r"\b(?:gh[pousr]_[A-Za-z0-9_]+|github_pat_[A-Za-z0-9_]+)\b")),
    ("personal-email", re.compile(r"\b(?:legland_s@hotmail\.com|[A-Z0-9._%+-]*sylvain[A-Z0-9._%+-]*@[A-Z0-9.-]+\.[A-Z]{2,})\b", re.I)),
    ("known-lan", re.compile(r"\b192\.168\.1\.\d{1,3}\b")),
    ("known-ssid", re.compile(r"Livebox-67C0")),
    ("known-password", re.compile(r"(sylvain\+20|solar\+20)")),
]
SKIP_SUFFIXES = {".jpg", ".jpeg", ".png", ".gif", ".pdf", ".bin", ".elf", ".map"}
SKIP_PATHS = {"scripts/pii_guard.py"}


def staged_files():
    out = subprocess.check_output(
        ["git", "diff", "--cached", "--name-only", "--diff-filter=ACM"], text=True
    )
    return [pathlib.Path(line.strip()) for line in out.splitlines() if line.strip()]


def main():
    bad = []
    for rel in staged_files():
        if str(rel) in SKIP_PATHS or rel.suffix.lower() in SKIP_SUFFIXES or not rel.exists():
            continue
        text = rel.read_text(encoding="utf-8", errors="ignore")
        for label, pattern in PATTERNS:
            match = pattern.search(text)
            if match:
                bad.append((str(rel), label, match.group(0)))
    if bad:
        print("[PII] blocked commit:")
        for path, label, value in bad:
            print(f" - {path}: {label}: {value}")
        return 1
    print("[PII] clean")
    return 0


if __name__ == "__main__":
    sys.exit(main())
