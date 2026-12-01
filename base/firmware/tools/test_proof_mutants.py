"""Only completed CBMC proofs may decide the result of a mutation check."""
import importlib.util
from pathlib import Path
import subprocess

import pytest

PATH = Path(__file__).resolve().parents[1] / "proofs/mutants.py"
SPEC = importlib.util.spec_from_file_location("firmware_mutants", PATH)
mutants = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(mutants)


@pytest.mark.parametrize(("code", "stdout", "stderr", "result", "messages"), [
    (10, "VERIFICATION FAILED", "", 0, ("caught ", "1 of 1 mutants caught")),
    (0, "VERIFICATION SUCCESSFUL", "", 1, ("MISSED", "0 of 1 mutants caught")),
    (6, "Parsing app_message.c", "parse error", 1, ("ERROR", "parse error", "0 of 1 mutants caught")),
    (6, "VERIFICATION FAILED", "solver error", 1, ("ERROR", "solver error", "0 of 1 mutants caught")),
    (10, "interrupted", "", 1, ("ERROR", "interrupted", "0 of 1 mutants caught")),
])
def test_mutation_check_counts_only_real_property_failures(monkeypatch, capsys, code, stdout, stderr, result, messages):
    monkeypatch.setattr(mutants, "MUTANTS", mutants.MUTANTS[:1])
    monkeypatch.setattr(mutants.subprocess, "run",
                        lambda args, **kwargs: subprocess.CompletedProcess(args, code, stdout, stderr))

    assert mutants.main() == result
    output = capsys.readouterr().out
    for message in messages:
        assert message in output


@pytest.mark.parametrize(("error", "message"), [
    (FileNotFoundError("CBMC executable unavailable"), "CBMC executable unavailable"),
    (subprocess.TimeoutExpired(["cbmc"], 900), "timed out after 900 s"),
])
def test_mutation_check_reports_runner_errors(monkeypatch, capsys, error, message):
    monkeypatch.setattr(mutants, "MUTANTS", mutants.MUTANTS[:1])

    def fail_to_run(*args, **kwargs):
        raise error

    monkeypatch.setattr(mutants.subprocess, "run", fail_to_run)

    assert mutants.main() == 1
    output = capsys.readouterr().out
    assert "ERROR" in output
    assert message in output
    assert "0 of 1 mutants caught" in output
