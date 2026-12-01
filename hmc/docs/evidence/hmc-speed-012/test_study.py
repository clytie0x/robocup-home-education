from study import simulate


def test_ideal_adapter_sends_each_command_before_completing():
    result, commands = simulate(("default", "blue", 0), "current", ideal=True)
    assert result["sim_state"] == "done"
    assert result["executive_state"] == "DONE"
    expected = ["follow_me", "wait", "find_bag", "pick_bag", "go_back", "drop_bag"]
    positions = [commands.index(action) for action in expected]
    assert positions == sorted(positions)
    assert result["score"] == 1115


def test_score_cutoff_matches_the_rulebook_limit():
    result, _ = simulate(("default", "blue", 0), "current")
    assert result["time_s"] <= 300.1
