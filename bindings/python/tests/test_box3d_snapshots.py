"""The batch coupling path -- the reason this fork exists.

One call per frame for N bodies, into a buffer an external solver can read
without copying.
"""
import ctypes

import numpy as np

from box3d import _ffi, api


def test_snapshot_dtype_matches_the_c_struct_exactly():
    assert api.SNAPSHOT_DTYPE.itemsize == ctypes.sizeof(_ffi.b3BodySnapshot)


def test_snapshot_dtype_offsets_match_ctypes():
    """The dtype is derived from ctypes offsets, which test_box3d_abi.py has
    already checked against the compiler. This asserts the derivation, so a
    change to derive_dtype cannot quietly break the chain."""
    for name in api.SNAPSHOT_DTYPE.names:
        _sub, offset = api.SNAPSHOT_DTYPE.fields[name]
        assert offset == getattr(_ffi.b3BodySnapshot, name).offset, name


def test_batch_snapshots_agree_with_per_body_getters():
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        ids = [w.add_dynamic_sphere(0.25, (i * 0.8, 0.0, 3.0)) for i in range(8)]
        for _ in range(45):
            w.step(1.0 / 60.0, 4)

        batch = api.positions_of(w.snapshots(ids))
        for i, bid in enumerate(ids):
            assert np.allclose(batch[i], w.body_position(bid), atol=1e-6), i


def test_snapshots_reuse_one_buffer():
    """The hot path allocates once. A per-frame allocation would defeat the
    point of a batch API."""
    with api.World() as w:
        ids = [w.add_dynamic_sphere(0.25, (0.0, 0.0, float(i))) for i in range(4)]
        a = w.snapshots(ids)
        b = w.snapshots(ids)
        assert a.__array_interface__["data"][0] == b.__array_interface__["data"][0]


def test_buffer_grows_when_more_bodies_are_requested():
    with api.World() as w:
        ids = [w.add_dynamic_sphere(0.2, (0.0, 0.0, float(i))) for i in range(40)]
        assert len(w.snapshots(ids[:4])) == 4
        assert len(w.snapshots(ids)) == 40


def test_invalid_id_is_reported_not_guessed():
    """An unresolvable id yields isValid False instead of raising, so a caller
    can pass a whole scene's ids without pre-filtering."""
    with api.World() as w:
        good = w.add_dynamic_sphere(0.25, (0.0, 0.0, 1.0))
        bad = _ffi.b3BodyId()
        out = w.snapshots([good, bad])
        assert bool(out["isValid"][0]) is True
        assert bool(out["isValid"][1]) is False


def test_static_and_dynamic_bodies_report_different_inverse_mass():
    with api.World() as w:
        ground = w.add_ground()
        ball = w.add_dynamic_sphere(0.5, (0.0, 0.0, 3.0))
        s = w.snapshots([ground, ball])
        assert s["invMass"][0] == 0.0        # static: infinite mass
        assert s["invMass"][1] > 0.0


def test_quaternions_come_back_in_xyzw_order():
    """Box3D is xyzw, like Warp and unlike Blender. An unrotated body is
    therefore (0, 0, 0, 1) -- if it read (1, 0, 0, 0) the order would be wxyz.
    """
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ball = w.add_dynamic_sphere(0.5, (0.0, 0.0, 0.0))
        q = api.quaternions_of(w.snapshots([ball]))[0]
        assert np.allclose(q, [0.0, 0.0, 0.0, 1.0]), q


def test_apply_impulses_wakes_and_moves_bodies():
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        ids = [w.add_dynamic_sphere(0.4, (i * 1.5, 0.0, 1.0)) for i in range(3)]
        for _ in range(300):
            w.step(1.0 / 60.0, 4)
        assert not any(w.snapshots(ids)["isAwake"])

        w.apply_impulses(ids, np.tile([0.0, 0.0, 5.0], (3, 1)), np.zeros((3, 3)))
        assert all(w.snapshots(ids)["isAwake"])

        before = api.positions_of(w.snapshots(ids))[:, 2].copy()
        for _ in range(6):
            w.step(1.0 / 60.0, 4)
        after = api.positions_of(w.snapshots(ids))[:, 2]
        assert np.all(after > before), "an upward impulse did not lift the bodies"


def test_positions_view_is_not_a_copy():
    with api.World() as w:
        ids = [w.add_dynamic_sphere(0.25, (0.0, 0.0, 2.0))]
        snaps = w.snapshots(ids)
        view = api.positions_of(snaps)
        assert view.base is not None, "positions_of copied instead of viewing"
