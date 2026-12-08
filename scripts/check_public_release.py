#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Automated public-release leak & hygiene auditor for Vela-RV64.

Scans every file under the repository root (excluding .git/ and build/) and
fails with exact file:line diagnostics if any forbidden internal codename,
foundry/PDK/backend/EDA/timing/area keyword, hardcoded host path, or NDA file
extension is detected.
"""

import argparse
import os
import re
import sys
from pathlib import Path
from typing import List, Pattern, Tuple

SKIP_DIRS = {".git", "build", "__pycache__"}

BANNED_EXTENSIONS = {
    ".lib",
    ".db",
    ".lef",
    ".tlef",
    ".gds",
    ".def",
    ".spef",
    ".ict",
}

# Case-insensitive substring patterns (never valid anywhere outside this auditor).
SUBSTRING_PATTERNS: List[Tuple[str, Pattern[str]]] = [
    (kw, re.compile(re.escape(kw), re.IGNORECASE))
    for kw in [
        "jishui",
        "急水江",
        "byteshell",
        "canglan",
        "tsmc",
        "28nm",
        "hpc+",
        "bwp12t",
        "bwp9t",
        "tem5n28",
        "openroad",
        "yosys",
        "sv2v",
        "synopsys",
        "post-grt",
        "post-cts",
        "post-drt",
        "multi-vt",
        "um^2",
        "µm²",
        "predictor_lab",
        "core_kernel",
        "/home/",
        "/opt/eda_pdk",
        "/opt/eda_pnr",
        "target_tsmc",
        "signoff",
        "foundry",
        "synthesizable",
        "synthesis",
    ]
]

# Case-insensitive word-boundary patterns for short acronyms/tokens.
WORD_PATTERNS: List[Tuple[str, Pattern[str]]] = [
    (kw, re.compile(rf"(?<![A-Za-z0-9_]){re.escape(kw)}(?![A-Za-z0-9_])", re.IGNORECASE))
    for kw in [
        "vcs",
        "uvm",
        "pnr",
        "lvt",
        "svt",
        "hvt",
        "ssg",
        "ffg",
        "mhz",
        "ghz",
        "pdk",
        "nda",
        "cts",
        "grt",
        "drt",
        "bwp",
        "vsp",
        "12t",
        "9t",
    ]
]

# Filenames themselves must also be free of internal/backend markers.
BANNED_PATH_TOKENS = [
    "jishui",
    "byteshell",
    "canglan",
    "tsmc",
    "28nm",
    "openroad",
    "yosys",
    "sv2v",
    "synopsys",
    "tem5n28",
    "bwp12t",
    "bwp9t",
]

# Explicit whitelist:
#   1) This auditor script itself defines the banned lists.
#   2) "GHz" is permitted ONLY inside the 3 SPEC2006 / DRAMsim3 harness/guide
#      files on lines that strictly reference SPEC2006 score/GHz normalization
#      or the DRAMsim3 --cpu-ghz clock ratio parameter.
SELF_REL = "scripts/check_public_release.py"

GHZ_ALLOWED_FILES = {
    "docs/QEMU_SPEC2006_GUIDE.md",
    "scripts/run_spec_simpoints.py",
    "dv/verilator/tb_soc_bench.cpp",
}

GHZ_ALLOWED_LINE_RE = re.compile(
    r"(--cpu-ghz|cpu_ghz|cpu-ghz|score/ghz|score_per_ghz|1(\.0)?\s*ghz|1ghz|dramsim3)",
    re.IGNORECASE,
)


def is_probably_binary(raw: bytes) -> bool:
    return b"\x00" in raw[:8192]


def audit_repo(root: Path) -> Tuple[int, List[str]]:
    violations: List[str] = []
    scanned_files = 0

    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        for fname in sorted(filenames):
            fpath = Path(dirpath) / fname
            rel = fpath.relative_to(root).as_posix()

            # 1. Check banned extensions
            ext = fpath.suffix.lower()
            if ext in BANNED_EXTENSIONS:
                violations.append(f"{rel}:0 [banned-ext:{ext}]: forbidden file extension")
                continue

            # 2. Check banned filename/path tokens
            rel_lower = rel.lower()
            for tok in BANNED_PATH_TOKENS:
                if tok in rel_lower:
                    violations.append(f"{rel}:0 [banned-path:{tok}]: forbidden path component")

            if rel == SELF_REL:
                continue

            scanned_files += 1
            try:
                raw = fpath.read_bytes()
            except OSError as exc:
                violations.append(f"{rel}:0 [read-error]: {exc}")
                continue

            if is_probably_binary(raw):
                continue

            text = raw.decode("utf-8", errors="replace")
            for lineno, line in enumerate(text.splitlines(), start=1):
                for kw, pat in SUBSTRING_PATTERNS:
                    if pat.search(line):
                        snippet = line.strip()[:120]
                        violations.append(f"{rel}:{lineno} [{kw}]: {snippet}")
                for kw, pat in WORD_PATTERNS:
                    if pat.search(line):
                        if (
                            kw == "ghz"
                            and rel in GHZ_ALLOWED_FILES
                            and GHZ_ALLOWED_LINE_RE.search(line)
                        ):
                            continue
                        snippet = line.strip()[:120]
                        violations.append(f"{rel}:{lineno} [{kw}]: {snippet}")

    return scanned_files, violations


def main() -> int:
    ap = argparse.ArgumentParser(description="Audit Vela-RV64 public release for leaks/hygiene")
    ap.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Repository root to audit (default: parent of scripts/)",
    )
    args = ap.parse_args()
    root = args.root.resolve()
    if not root.is_dir():
        print(f"[ERR] Repository root does not exist: {root}", file=sys.stderr)
        return 1

    scanned, violations = audit_repo(root)
    if violations:
        print(
            f"[FAIL] Public release audit found {len(violations)} violation(s) "
            f"across {scanned} scanned file(s):",
            file=sys.stderr,
        )
        for v in violations:
            print(f"  {v}", file=sys.stderr)
        return 1

    print(f"[PASS] Public release audit clean ({scanned} file(s) scanned, 0 violations).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
