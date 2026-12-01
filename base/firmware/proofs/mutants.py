"""Do the proofs catch real bugs? Each mutant below is a bug that would matter on the robot. It is
put into a copy of the firmware, and the proof named next to it must then FAIL. A mutant that
passes means a proof has lost its teeth (an assumption too strong, a check gone), so this
script exits non-zero.

Run from base/firmware: python proofs/mutants.py   (make proofs-mutants does this; needs cbmc)
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FIRMWARE = os.path.dirname(HERE)
CHECKS = ["--bounds-check", "--pointer-check", "--signed-overflow-check", "--div-by-zero-check",
          "--unwind", "70", "--unwinding-assertions"]
PROOFS = {  # harness: the other sources it is built with
    "parser_step": ["../protocol.c"],
    "app_init": ["../control.c", "../safety.c", "../odom.c"],
    "app_message": ["../control.c", "../safety.c", "../odom.c"],
    "app_tick": ["../safety.c"],
}

# (what the bug is, file, text before, text after, the proof that must catch it)
MUTANTS = [
    ("a drive command is obeyed during an encoder fault", "app.c",
     "        if (a->safety.faults) {\n            return; /* a fault holds", "        if (0) {\n            return; /* a fault holds",
     "app_message"),
    ("O# (any message) clears the encoder faults", "app.c",
     "    case MSG_ODOM:\n", "    case MSG_ODOM:\n        safety_clear_faults(&a->safety);\n", "app_message"),
    ("E# keeps the drive command alive", "app.c",
     "    case MSG_ENCODERS:\n", "    case MSG_ENCODERS:\n        safety_drive_received(&a->safety, now);\n", "app_message"),
    ("U# starts the bootloader while the PWM is not zero", "app.c",
     "&& a->pwm[0] == 0.0f &&\n           a->pwm[1] == 0.0f;", ";", "app_message"),
    ("U# starts the bootloader while a wheel still turns", "app.c",
     "(m->kind == MSG_BOOTLOADER && !wheels_still(a))", "0", "app_message"),
    ("M# sets the wheel targets directly", "app.c",
     "        a->max_speed = m->max_speed_mps;", "        a->max_speed = m->max_speed_mps;\n        a->ramped.left = 0.0f;",
     "app_message"),
    ("M# can raise the speed past Kvmax", "app.c",
     "fminf(a->max_speed, a->p.vmax)", "a->max_speed", "app_tick"),
    ("Kvmax's bound is raised to 0.5 m/s (past the 0.20 requirement)", "params.c",
     '{"vmax", offsetof(params, vmax), 0.0f, 0.20f}', '{"vmax", offsetof(params, vmax), 0.0f, 0.50f}', "app_tick"),
    ("Kbrake can be set to a crawl (0.01 m/s^2)", "params.c",
     '{"brake", offsetof(params, brake), 0.25f, 1.5f}', '{"brake", offsetof(params, brake), 0.01f, 1.5f}', "app_tick"),
    ("a silent Pi keeps the base driving (no command timeout)", "app.c",
     "body_to_wheels(expired ? 0.0f : a->cmd_v, expired ? 0.0f : a->cmd_w,",
     "body_to_wheels(a->cmd_v, a->cmd_w,", "app_tick"),
    ("a fault ramps down instead of cutting the motors", "app.c",
     "    if (a->safety.faults) {\n        hold_motors(a);\n    } else {", "    {", "app_tick"),
    ("the parser writes one byte past its buffer", "protocol.c",
     "if (p->length < PROTOCOL_MAX_MESSAGE) {", "if (p->length <= PROTOCOL_MAX_MESSAGE) {", "parser_step"),
    ("a parameter name may fill its buffer with no end", "protocol.c",
     "name_length >= PARAM_NAME_MAX", "name_length > PARAM_NAME_MAX", "parser_step"),
    # (trailing bytes after a drive message, "F027|+034xyz", would still give bounded speeds: that is the
    # exact grammar, which base/pi/tests/test_firmware_link.py checks, not a rule proved here)
    ("a speed digit may be ':' (reads as 10, so 11.1 m/s)", "protocol.c",
     "if (s[i] < '0' || s[i] > '9') {", "if (s[i] < '0' || s[i] > ':') {", "parser_step"),
    ("power-up starts with a drive command in force", "safety.c",
     "    s->driven_since_boot = 0;", "    s->driven_since_boot = 1;", "app_init"),
]


def cbmc(work, proof):
    sources = [proof + ".c"] + PROOFS[proof]
    try:
        run = subprocess.run(["cbmc"] + sources + CHECKS, cwd=os.path.join(work, "proofs"),
                             capture_output=True, text=True, timeout=900)
    except subprocess.TimeoutExpired as error:
        return "ERROR", f"cbmc timed out after {error.timeout:g} s"
    except OSError as error:
        return "ERROR", f"could not start cbmc: {error}"

    lines = run.stdout.splitlines()
    if run.returncode == 10 and "VERIFICATION FAILED" in lines:
        return "caught", ""
    if run.returncode == 0 and "VERIFICATION SUCCESSFUL" in lines:
        return "MISSED", ""
    diagnostics = "\n".join(part.strip() for part in (run.stdout, run.stderr) if part.strip())
    summary = f"cbmc exited with status {run.returncode} without a matching verification result"
    return "ERROR", "\n".join(filter(None, (summary, diagnostics)))


def main():
    caught = 0
    for what, name, before, after, proof in MUTANTS:
        work = tempfile.mkdtemp(prefix="mutant-")
        try:
            for item in os.listdir(FIRMWARE):
                path = os.path.join(FIRMWARE, item)
                if item.endswith((".c", ".h")):
                    shutil.copy(path, work)
            shutil.copytree(HERE, os.path.join(work, "proofs"))
            target = os.path.join(work, name)
            text = open(target).read()
            if text.count(before) != 1:
                print("MUTANT DID NOT APPLY (the code changed; update mutants.py): %s" % what)
                continue
            open(target, "w").write(text.replace(before, after))
            status, diagnostics = cbmc(work, proof)
            print("%-7s  %-66s %s" % (status, what, proof))
            if diagnostics:
                print(diagnostics)
            caught += status == "caught"
        finally:
            shutil.rmtree(work)
    print("%d of %d mutants caught" % (caught, len(MUTANTS)))
    return 0 if caught == len(MUTANTS) else 1


if __name__ == "__main__":
    sys.exit(main())
