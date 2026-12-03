"""Reject unfinished markers newly added to production code in a PR."""

import re
import subprocess
import sys
from pathlib import PurePosixPath

SOURCE_TYPES = {".py", ".c", ".h", ".cc", ".cpp", ".hpp", ".sh", ".ps1", ".js", ".ts", ".rs"}
MARKER = re.compile(r"^\s*(?:#|//|/\*|\*)\s*(?:TODO|FIXME|XXX|HACK)\b|^\s*raise\s+NotImplementedError\b")


def is_production_source(path):
    source = PurePosixPath(path)
    return (
        source.suffix in SOURCE_TYPES
        and not {"tests", "test"}.intersection(source.parts)
        and not source.name.startswith("test_")
    )


def violations(patch):
    path = ""
    line = 0
    for entry in patch.splitlines():
        if entry.startswith("diff --git "):
            path = ""
        elif entry.startswith("+++ b/"):
            path = entry[6:].rstrip("\t")
        elif entry.startswith("@@"):
            line = int(re.search(r" \+(\d+)", entry).group(1))
        elif entry.startswith("+"):
            if is_production_source(path) and MARKER.search(entry[1:]):
                yield f"{path}:{line}"
            line += 1
        elif entry.startswith(" "):
            line += 1


def main():
    base, head = sys.argv[1:]
    patch = subprocess.check_output(
        ["git", "diff", "--no-color", "--no-ext-diff", "--unified=0", f"{base}...{head}", "--"],
        encoding="utf-8",
        errors="replace",
    )
    findings = list(violations(patch))
    for location in findings:
        print(f"{location}: incomplete code; implement it or keep it out of this PR")
    return int(bool(findings))


if __name__ == "__main__":
    raise SystemExit(main())
