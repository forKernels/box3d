"""The batch WRITE path.

Every other batch entry point reads: GetSnapshots, GetGeometries,
GetClosestPoints. ApplyImpulses writes, but writes forces, not poses. Without a
batch pose write, a host animating N colliders -- pushing a rig's poses into the
solver every frame -- pays N ctypes calls per frame, losing the batching exactly
where a real scene needs it most.

These cover the three functions this fork adds to close that gap.
"""
import numpy as np
import pytest

from box3d import _ffi, api


def _identity_quats(n):
    return np.tile(np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32), (n, 1))


# --- the functions exist and are bound ------------------------------------

def test_the_three_batch_writes_are_bound():
    for name in ("b3Body_SetTargetTransforms", "b3Body_SetTransforms",
                 "b3Body_SetVelocities"):
        assert name in _ffi.PROTOTYPES, name


def test_transform_dtype_matches_the_c_struct():
    import ctypes
    assert api.TRANSFORM_DTYPE.itemsize == ctypes.sizeof(_ffi.b3Transform)


# --- teleport -------------------------------------------------------------

def test_teleport_moves_every_body_in_one_call():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ids = [w.add_dynamic_sphere(0.3, (0.0, 0.0, 0.0)) for _ in range(6)]
        target = np.stack([np.arange(6), np.zeros(6), np.full(6, 4.0)], axis=1).astype(np.float32)

        moved = w.teleport(ids, positions=target)

        assert moved == 6
        assert np.allclose(api.positions_of(w.snapshots(ids)), target)


def test_teleport_leaves_rotation_alone_when_not_given():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ids = [w.add_dynamic_sphere(0.3, (0.0, 0.0, 1.0)) for _ in range(3)]
        before = api.quaternions_of(w.snapshots(ids)).copy()
        w.teleport(ids, positions=np.zeros((3, 3), dtype=np.float32))
        assert np.allclose(api.quaternions_of(w.snapshots(ids)), before)


def test_teleport_leaves_position_alone_when_only_rotation_is_given():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ids = [w.add_dynamic_sphere(0.3, (1.0, 2.0, 3.0)) for _ in range(3)]
        w.teleport(ids, rotations=_identity_quats(3))
        assert np.allclose(api.positions_of(w.snapshots(ids)), [1.0, 2.0, 3.0])


def test_teleport_skips_invalid_ids_and_reports_the_count():
    with api.World() as w:
        good = w.add_dynamic_sphere(0.3, (0.0, 0.0, 1.0))
        ids = [good, _ffi.b3BodyId()]
        moved = w.teleport(ids, positions=np.zeros((2, 3), dtype=np.float32))
        assert moved == 1


# --- push_transforms: the kinematic path ----------------------------------

def test_push_transforms_drives_every_body_in_one_call():
    """Bodies start well separated: spawning them coincident makes them
    interpenetrate, and the contact solver then pushes them apart, which shows
    up as drift that has nothing to do with the batch write.

    The tolerance is loose on purpose -- b3Body_SetTargetTransform reaches the
    target by setting velocity, and its own documentation says the result "will
    be close but maybe not exact".
    """
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        start = np.stack([np.arange(4) * 3.0, np.zeros(4), np.zeros(4)], axis=1)
        ids = [w.add_dynamic_sphere(0.3, tuple(p)) for p in start]
        target = np.stack([np.arange(4) * 3.0 + 1.0, np.zeros(4), np.full(4, 1.0)],
                          axis=1).astype(np.float32)

        driven = w.push_transforms(ids, target, _identity_quats(4), 1.0 / 60.0)
        assert driven == 4

        w.step(1.0 / 60.0, 4)
        reached = api.positions_of(w.snapshots(ids))
        assert np.allclose(reached, target, atol=0.02), reached


def test_push_transforms_gives_bodies_velocity_where_teleport_does_not():
    """The distinction that matters: driving toward a pose makes contacts
    behave as though the body moved; teleporting leaves it with no velocity, so
    the solver sees a body that arrived without travelling."""
    target = np.array([[0.0, 0.0, 3.0]], dtype=np.float32)

    with api.World(gravity=(0.0, 0.0, 0.0)) as a:
        ida = [a.add_dynamic_sphere(0.3, (0.0, 0.0, 0.0))]
        a.push_transforms(ida, target, _identity_quats(1), 1.0 / 60.0)
        driven_v = a.snapshots(ida)["linearVelocity"][0].copy()

    with api.World(gravity=(0.0, 0.0, 0.0)) as b:
        idb = [b.add_dynamic_sphere(0.3, (0.0, 0.0, 0.0))]
        b.teleport(idb, positions=target)
        teleported_v = b.snapshots(idb)["linearVelocity"][0].copy()

    assert driven_v[2] > 1.0, f"push_transforms gave no velocity: {driven_v}"
    assert np.allclose(teleported_v, 0.0), f"teleport gave velocity: {teleported_v}"


def test_push_transforms_skips_static_bodies():
    with api.World() as w:
        static = w.add_ground()
        dynamic = w.add_dynamic_sphere(0.3, (0.0, 0.0, 2.0))
        driven = w.push_transforms([static, dynamic],
                                   np.zeros((2, 3), dtype=np.float32),
                                   _identity_quats(2), 1.0 / 60.0)
        assert driven == 1


def test_an_animated_collider_pushes_a_dynamic_body():
    """The end-to-end reason this exists: a host-driven collider must actually
    push things, which is what velocity-driving buys over teleporting."""
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        pusher = w.add_box((0.5, 0.5, 0.5), (-3.0, 0.0, 0.0), dynamic=True)
        ball = w.add_dynamic_sphere(0.4, (0.0, 0.0, 0.0))

        x = -3.0
        for _ in range(90):
            x += 0.05
            w.push_transforms([pusher], np.array([[x, 0.0, 0.0]], dtype=np.float32),
                              _identity_quats(1), 1.0 / 60.0)
            w.step(1.0 / 60.0, 4)

        ball_x = api.positions_of(w.snapshots([ball]))[0][0]
        assert ball_x > 0.2, f"the collider did not push the ball (x={ball_x})"


# --- set_velocities -------------------------------------------------------

def test_set_velocities_writes_linear_and_angular():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ids = [w.add_dynamic_sphere(0.3, (float(i), 0.0, 1.0)) for i in range(4)]
        lin = np.tile([0.0, 0.0, 2.5], (4, 1)).astype(np.float32)
        ang = np.tile([0.0, 1.5, 0.0], (4, 1)).astype(np.float32)

        assert w.set_velocities(ids, linear=lin, angular=ang) == 4

        s = w.snapshots(ids)
        assert np.allclose(s["linearVelocity"], lin, atol=1e-5)
        assert np.allclose(s["angularVelocity"], ang, atol=1e-5)


def test_set_velocities_leaves_the_other_component_alone():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ids = [w.add_dynamic_sphere(0.3, (0.0, 0.0, 1.0)) for _ in range(2)]
        w.set_velocities(ids, linear=np.tile([1.0, 0.0, 0.0], (2, 1)).astype(np.float32),
                         angular=np.tile([0.0, 0.0, 2.0], (2, 1)).astype(np.float32))
        w.set_velocities(ids, linear=np.zeros((2, 3), dtype=np.float32))

        s = w.snapshots(ids)
        assert np.allclose(s["linearVelocity"], 0.0)
        assert np.allclose(s["angularVelocity"][:, 2], 2.0), "angular was clobbered"


def test_set_velocities_skips_static_bodies():
    with api.World() as w:
        static = w.add_ground()
        dyn = w.add_dynamic_sphere(0.3, (0.0, 0.0, 2.0))
        written = w.set_velocities([static, dyn],
                                   linear=np.zeros((2, 3), dtype=np.float32))
        assert written == 1


# --- the round trip -------------------------------------------------------

def test_write_then_read_round_trips():
    """One batch write in, one batch read out -- the shape a per-frame host
    loop actually uses."""
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        n = 32
        ids = [w.add_dynamic_sphere(0.2, (0.0, 0.0, 0.0)) for _ in range(n)]
        pos = np.random.default_rng(0).uniform(-5, 5, (n, 3)).astype(np.float32)

        assert w.teleport(ids, positions=pos, rotations=_identity_quats(n)) == n
        assert np.allclose(api.positions_of(w.snapshots(ids)), pos, atol=1e-5)
