"""Run incident regressions and fail if any are skipped or xfailed."""

import subprocess
import sys
import tempfile
from pathlib import Path
from xml.etree import ElementTree


def main():
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / "regressions.xml"
        subprocess.run(
            [sys.executable, "-m", "pytest", "-q", "-o", "xfail_strict=true", f"--junitxml={report}", *sys.argv[1:]],
            check=True,
        )
        suite = ElementTree.parse(report)
        if not suite.findall(".//testcase") or suite.findall(".//testcase/skipped"):
            raise SystemExit("Every incident regression must execute and pass.")


if __name__ == "__main__":
    main()
