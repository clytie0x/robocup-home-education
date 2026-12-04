"""Retry rewards use per-try time; reports retain collisions from every try."""

import pytest

from rl_grasp import env as env_module, evaluate


def test_retry_reward_charges_only_its_own_time(monkeypatch):
    env = env_module.GraspEnv(nominal=True, max_tries=2)
    env.reset(seed=4)

    def run_try(model, data, kin, reading, action, clock):
        data.time += 12.0
        return {
            "success": env.tries == 1,
            "collision": False,
            "dropped": False,
            "time_s": data.time - clock,
            "grasped": env.tries == 1,
            "bottom": 0.03,
        }

    # Replace only the physics execution, keeping real reset, reward and reporting.
    monkeypatch.setattr(env_module, "run_try", run_try)
    _, first_reward, done, first = env.step([0.0] * 6)
    assert first_reward == pytest.approx(-1.2)
    assert not done
    assert first["time_s"] == pytest.approx(12.0)

    _, second_reward, done, second = env.step([0.0] * 6)
    assert done
    assert second["time_s"] == pytest.approx(24.0)
    assert second_reward == pytest.approx(8.8)


@pytest.mark.parametrize(
    "hits, expected",
    [([True, False], "1"), ([True, True], "1"), ([False, False], "0")],
    ids=["early-collision", "count-episode-once", "clean-retries"],
)
def test_report_counts_collisions_across_all_retries(monkeypatch, hits, expected):
    class ReplayEnv:
        def __init__(self, **kwargs):
            self.index = 0

        def reset(self, seed):
            self.index = 0
            return [], {}

        def step(self, action):
            collision = hits[self.index]
            self.index += 1
            done = self.index == 2
            return [], 0.0, done, {
                "success": done and not collision,
                "collision": collision,
                "dropped": False,
                "time_s": 12.0 * self.index,
            }

    monkeypatch.setattr(evaluate, "GraspEnv", ReplayEnv)
    report = evaluate.run("scripted", 1, 4, True, 2)
    fields = dict(line.split(": ", 1) for line in report.splitlines())
    assert fields["collision_count"] == expected
    if hits[-1] is False:
        assert fields["median_time_s"] == "24.000"
