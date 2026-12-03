"""Guard the lab's feasibility screen; do not modify simulator scoring."""

import distance_bounds as bounds


def test_return_radius_and_car_radius_reduce_only_the_optimistic_bound():
    assert bounds.visit_bound((0.0, 0.0), (0.0, 0.0), (20.0, 0.0), 3.0) == 33.0


def test_eindhoven_is_already_impossible_using_car_only():
    rows = [r for r in bounds.calculate() if r["map"] == "eindhoven2024"]
    assert len(rows) == 3
    assert all(r["car_only_m"] > bounds.SPEED * bounds.TIME_LIMIT for r in rows)
    assert all(r["impossible_at_cap"] for r in rows)


def test_screen_does_not_claim_feasible_default_will_pass():
    rows = [r for r in bounds.calculate() if r["map"] == "default"]
    assert len(rows) == 3
    assert all(not r["impossible_at_cap"] for r in rows)
