"""Check deploy routing with a fake SSH command, without connecting to a robot."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

DEPLOY = Path(__file__).resolve().parents[2] / "tools/deploy.sh"
if not DEPLOY.is_file():
    pytest.skip("deploy.sh is only in the repository", allow_module_level=True)

RUN = r"""
set -e
if command -v cygpath >/dev/null; then
    set -- "$(cygpath -u "$1")" "$(cygpath -u "$2")" "$(cygpath -u "$3")" "$(cygpath -u "$4")" "${@:5}"
fi
export PATH="$1:$PATH" DEPLOY_TEST_LOG="$2" DEPLOY_TEST_PI="$3"
if [[ "$(command -v ssh)" != "$1/ssh" ]]; then
    echo "Fake SSH is not first in PATH" >&2
    exit 99
fi
script=$4
shift 4
exec bash "$script" "$@"
"""

SSH = r"""#!/usr/bin/env bash
cmd="${!#}"
printf '%s\n' "$cmd" >> "$DEPLOY_TEST_LOG"
if [[ "$cmd" != true ]]; then
    if [[ "$cmd" == "bash -s" ]]; then
        cmd=$(cat)
        cmd="${cmd//cd ~\/hmc-base/cd \"\$DEPLOY_TEST_PI\"}"
        bash -c "$cmd"
    else
        cat > /dev/null
    fi
fi
if [[ "$cmd" == *"colcon build"* ]]; then
    cmd="${cmd//source \/opt\/ros\/jazzy\/setup.bash/true}"
    cmd="${cmd//cd ~\/so100_ws/true}"
    cmd="${cmd//cd ~\/ros2_ws/true}"
    bash -c "$cmd"
fi
"""


@pytest.fixture
def deploy(tmp_path):
    git = shutil.which("git")
    assert git, "The deployment script needs git"
    git_bash = Path(git).parent.parent / "bin/bash.exe"
    bash = str(git_bash) if os.name == "nt" and git_bash.is_file() else shutil.which("bash")
    if not bash:
        pytest.skip("Bash is required to run deploy.sh")

    fake = tmp_path / "fake-ssh"
    fake.mkdir()
    for name, body in {
        "ssh": SSH,
        "colcon": "#!/usr/bin/env bash\nprintf 'colcon ran\\n'\nexit \"$DEPLOY_TEST_COLCON_EXIT\"\n",
    }.items():
        path = fake / name
        path.write_text(body, encoding="ascii", newline="\n")
        path.chmod(0o755)
    log = tmp_path / "commands"
    pi = tmp_path / "pi"
    venv_bin = pi / ".venv/bin"
    venv_bin.mkdir(parents=True)
    for name, body in {
        "python": '#!/usr/bin/env bash\n[[ "$2" != "import hypothesis" ]]\n',
        "pip": '#!/usr/bin/env bash\nprintf "pip %s %s\\n" "$1" "$2" >> "$DEPLOY_TEST_LOG"\n',
    }.items():
        path = venv_bin / name
        path.write_text(body, encoding="ascii", newline="\n")
        path.chmod(0o755)

    def run(*args, colcon_exit=0):
        env = dict(os.environ, DEPLOY_TEST_COLCON_EXIT=str(colcon_exit))
        env.pop("BASH_ENV", None)
        result = subprocess.run(
            [bash, "-c", RUN, "deploy-test", str(fake), str(log), str(pi), str(DEPLOY), *args],
            env=env, capture_output=True, text=True, timeout=30,
        )
        assert log.is_file(), result.stdout + result.stderr
        return result, log.read_text(encoding="ascii")
    return run


def test_dry_run_shows_optional_package_targets_without_sending(deploy):
    result, commands = deploy("--dry-run", "--arm", "--voice")
    assert result.returncode == 0, result.stderr
    assert "~/so100_ws/src/so100_driver" in result.stdout
    assert "~/so100_ws/webcam_view.py" in result.stdout
    assert "~/ros2_ws/src/voice_assistant" in result.stdout
    assert "cat >" not in commands
    assert "python3 - hold" not in commands


@pytest.mark.parametrize(("option", "version"), [
    ("--arm", "~/so100_ws/src/VERSION.json"),
    ("--voice", "~/ros2_ws/src/voice_assistant/VERSION.json"),
])
def test_colcon_failure_fails_deploy_before_writing_optional_version(deploy, option, version):
    result, commands = deploy(option, colcon_exit=37)
    assert result.returncode == 37, result.stdout + result.stderr
    assert "colcon ran" in result.stdout
    assert "deploy ok:" not in result.stdout
    assert f"cat > {version}" not in commands
    assert "python3 - release" in commands


def test_pi_provisions_hypothesis_when_missing(deploy):
    result, commands = deploy()
    assert result.returncode == 0, result.stdout + result.stderr
    assert "pip install hypothesis" in commands.splitlines()
