from mullet_localization.guard import DivergenceGuard

STILL = [0.0, 0.0, 0.0]


def run(guard, samples, dt=0.1, t0=100.0):
    """samples: list of (p, v); each stamped dt apart and checked 25 ms later. Returns the results."""
    return [guard.check(t0 + i * dt + 0.025, t0 + i * dt, p, v) for i, (p, v) in enumerate(samples)]


def test_hover_and_normal_flight_pass():
    g = DivergenceGuard()
    walk = [([0.5 * i * 0.1, 0.0, -2.0], [0.5, 0.0, 0.0]) for i in range(100)]
    assert all(run(g, walk)) and g.reason is None


def test_todays_divergence_trips_and_latches():
    # 2026-11-28: FAST-LIO at (32 km, -40 km, 60 km), ~1 km/s, drone on the ground.
    g = DivergenceGuard()
    assert run(g, [(STILL, STILL)] * 5 + [([32299.0, -39912.0, 60450.0], [385.0, -751.0, 963.0])]) \
        == [True] * 5 + [False]
    assert 'speed' in g.reason
    # Latched: good data afterwards is still refused.
    assert not g.check(200.025, 200.0, STILL, STILL)


def test_position_jump_with_plausible_velocity_trips():
    g = DivergenceGuard()
    assert run(g, [(STILL, STILL), ([3.0, 0.0, 0.0], STILL)]) == [True, False]
    assert 'jumped' in g.reason


def test_clock_jump_trips():
    g = DivergenceGuard()
    assert g.check(100.025, 100.0, STILL, STILL)
    assert not g.check(100.0 + 3600, 100.1, STILL, STILL)  # Orin clock synced under a running stack
    assert 'clock' in g.reason


def test_stamp_going_back_trips():
    g = DivergenceGuard()
    assert g.check(100.025, 100.0, STILL, STILL)
    assert not g.check(100.035, 99.99, STILL, STILL)


def test_non_finite_trips():
    g = DivergenceGuard()
    assert not g.check(100.025, 100.0, [float('nan'), 0.0, 0.0], STILL)


def test_slow_drift_against_good_gnss_trips_after_hold():
    # Degenerate LIO over an open field: 2 m/s of drift while GNSS says the drone hovers.
    g = DivergenceGuard()
    ok = []
    for i in range(20):
        t = 100.0 + i * 0.1
        g.gps(t, 0.0, 0.0, 0.2, True)
        ok.append(g.check(t + 0.025, t, [0.2 * i, 0.0, 0.0], [2.0, 0.0, 0.0]))
    assert all(ok[:10]) and not ok[-1]  # tolerated for 1 s, then tripped
    assert 'GNSS' in g.reason


def test_heading_does_not_matter_against_gnss():
    # Same speed, different direction: LIO's world heading is arbitrary, so this must pass.
    g = DivergenceGuard()
    for i in range(30):
        t = 100.0 + i * 0.1
        g.gps(t, 3.0, 0.0, 0.2, True)
        assert g.check(t + 0.025, t, [0.0, 0.3 * i, 0.0], [0.0, 3.0, 0.0])


def test_poor_or_stale_gnss_is_ignored():
    g = DivergenceGuard()
    for i in range(30):
        t = 100.0 + i * 0.1
        g.gps(t, 0.0, 0.0, 2.0, True)  # under trees: 2 m/s accuracy
        assert g.check(t + 0.025, t, [0.2 * i, 0.0, 0.0], [2.0, 0.0, 0.0])
    g = DivergenceGuard()
    g.gps(100.0, 0.0, 0.0, 0.2, True)  # last GNSS 1 s before: stale
    assert all(run(g, [([0.2 * i, 0.0, 0.0], [2.0, 0.0, 0.0]) for i in range(30)], t0=101.0))
