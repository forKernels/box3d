"""Two identical runs must produce identical state.

Box3D's own docs treat its state hash as a determinism oracle. This is the
Python-side version of the same check, and it is what makes a baked simulation
reproducible rather than merely plausible.
"""
import numpy as np

from box3d import api


def _run(steps, seed_offset=0.0):
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        ids = [w.add_dynamic_sphere(0.3, (i * 0.12 + seed_offset, 0.0, 2.0 + i * 0.7))
               for i in range(12)]
        for _ in range(steps):
            w.step(1.0 / 60.0, 4)
        return api.positions_of(w.snapshots(ids)).copy()


def test_two_identical_runs_agree_bit_for_bit():
    assert np.array_equal(_run(90), _run(90))


def test_a_longer_run_differs():
    """Guards against the test above passing because nothing ever moved."""
    assert not np.array_equal(_run(10), _run(90))


def test_a_different_initial_condition_differs():
    """Guards against the comparison being insensitive to state."""
    assert not np.array_equal(_run(90), _run(90, seed_offset=0.05))


def test_repeated_runs_stay_identical_across_many_trials():
    reference = _run(60)
    for _ in range(4):
        assert np.array_equal(_run(60), reference)


def test_stepping_in_two_halves_matches_stepping_all_at_once():
    """n steps is n steps: the caller owning the clock must not change the
    result, which is what lets Box3D take part in a co-simulation."""
    with api.World(gravity=(0.0, 0.0, -10.0)) as a:
        a.add_ground()
        ia = [a.add_dynamic_sphere(0.3, (i * 0.2, 0.0, 2.0)) for i in range(6)]
        for _ in range(80):
            a.step(1.0 / 60.0, 4)
        one_go = api.positions_of(a.snapshots(ia)).copy()

    with api.World(gravity=(0.0, 0.0, -10.0)) as b:
        b.add_ground()
        ib = [b.add_dynamic_sphere(0.3, (i * 0.2, 0.0, 2.0)) for i in range(6)]
        for _ in range(40):
            b.step(1.0 / 60.0, 4)
        for _ in range(40):
            b.step(1.0 / 60.0, 4)
        halves = api.positions_of(b.snapshots(ib)).copy()

    assert np.array_equal(one_go, halves)
