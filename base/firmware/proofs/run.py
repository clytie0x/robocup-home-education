"""Run every firmware proof: one line each, exit code 1 if any fails. Needs cbmc (apt install cbmc).

    python proofs/run.py           the proofs, their canaries, the mutants, and 10 million samples of the two
                                   slow lemmas (about 1.5 min)
    python proofs/run.py --slow    also the two float lemmas that take long (see README.md)

Run from base/firmware (make proofs does). What each proof says is in README.md.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
CHECKS = ["--bounds-check", "--pointer-check", "--signed-overflow-check", "--div-by-zero-check",
          "--unwind", "70", "--unwinding-assertions"]
FLOAT_CHECKS = ["--float-overflow-check", "--nan-check"]

# (name, the cbmc arguments)
PROOFS = [
    ("parser_step: any byte keeps the parser in bounds, hands on only well-formed messages",
     ["parser_step.c", "../protocol.c"] + CHECKS),
    ("app_init: power-up satisfies the invariant, motors at zero, no command in force",
     ["app_init.c", "../control.c", "../safety.c", "../odom.c"] + CHECKS),
    ("app_message: any message keeps the invariant and the message rules",
     ["app_message.c", "../control.c", "../safety.c", "../odom.c"] + CHECKS),
    ("app_tick: any tick keeps the invariant, the duty in range, and stops when told",
     ["app_tick.c", "../safety.c"] + CHECKS),
    ("lemma speed_update: the window stays in bounds, the speed is a bounded number",
     ["control_lemmas.c", "../control.c", "--function", "lemma_speed_update"] + CHECKS + FLOAT_CHECKS),
    ("lemma wheel_pi: duty within +-100 %, integral bounded, zero target gives zero duty",
     ["control_lemmas.c", "../control.c", "--function", "lemma_wheel_pi"] + CHECKS + FLOAT_CHECKS),
]
SLOW = [
    ("lemma body_to_wheels: neither wheel passes the cap (plus 2 ulps)",
     ["control_lemmas.c", "../control.c", "--function", "lemma_body_to_wheels"] + CHECKS + FLOAT_CHECKS),
    ("lemma ramp_wheels: the ramp stays under the safe speed and stops within 160 ticks",
     ["control_lemmas.c", "../control.c", "--function", "lemma_ramp_wheels"] + CHECKS + FLOAT_CHECKS),
]


def cbmc(args, timeout):
    try:
        run = subprocess.run(["cbmc"] + args, cwd=HERE, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return "timeout", ""
    if "VERIFICATION SUCCESSFUL" in run.stdout:
        return "proved", run.stdout
    if "VERIFICATION FAILED" in run.stdout:
        return "FAILED", run.stdout
    return "ERROR", run.stdout + run.stderr


def canary_reached(args, timeout):
    """The canary (contracts.h) must fail: then the end of the proof is reachable, not ruled out."""
    status, out = cbmc(args + ["-DCANARY"], timeout)
    return status == "FAILED" and any("canary" in line and "FAILURE" in line for line in out.splitlines())


def sample_slow_lemmas(samples="10000000"):
    """The lemmas in SLOW, sampled with gcc (sample_lemmas.c): evidence until CBMC proves them."""
    work = tempfile.mkdtemp(prefix="sample-lemmas-")
    try:
        exe = os.path.join(work, "sample_lemmas")
        subprocess.run(["gcc", "-std=c99", "-O2", "-ffp-contract=off", "-o", exe, "sample_lemmas.c", "../control.c",
                        "-lm"], cwd=HERE, check=True)
        run = subprocess.run([exe, samples], capture_output=True, text=True)
        for line in run.stdout.splitlines():
            print("sampled  %s" % line)
        return run.returncode == 0
    finally:
        shutil.rmtree(work)


def main():
    slow = "--slow" in sys.argv
    bad = 0
    for name, args in PROOFS + (SLOW if slow else []):
        timeout = 3600 if (name, args) in SLOW else 900
        status, out = cbmc(args, timeout)
        if status == "proved" and not canary_reached(args, timeout):
            status = "VACUOUS"  # passed, but its assumptions rule out every case
        print("%-8s %s" % (status, name))
        if status != "proved":
            bad += 1
            print("\n".join(line for line in out.splitlines() if "FAILURE" in line or "error" in line.lower()))
    if not slow:
        bad += not sample_slow_lemmas()
    mutants = subprocess.run([sys.executable, os.path.join(HERE, "mutants.py")], cwd=os.path.dirname(HERE))
    bad += mutants.returncode != 0
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
