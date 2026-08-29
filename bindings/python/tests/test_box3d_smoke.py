"""The engine actually simulates, driven from Python."""
import numpy as np

from box3d import api


def test_a_sphere_falls_and_rests_on_the_ground():
    """Checks the physics, not just that the calls return.

    Ground top is 0.0 and the ball's radius is 0.5, so a correct simulation
    leaves the centre at 0.5. Asserting "it moved" would pass on a broken
    integrator; asserting the resting height would not.
    """
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        ball = w.add_dynamic_sphere(0.5, (0.0, 0.0, 5.0))

        assert w.body_position(ball)[2] == 5.0
        for _ in range(240):
            w.step(1.0 / 60.0, 4)

        z = w.body_position(ball)[2]
        assert z == 0.5 or abs(z - 0.5) < 0.02, f"rested at {z}, expected ~0.5"


def test_a_body_falls_through_nothing_when_there_is_no_ground():
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        ball = w.add_dynamic_sphere(0.5, (0.0, 0.0, 0.0))
        for _ in range(60):
            w.step(1.0 / 60.0, 4)
        assert w.body_position(ball)[2] < -1.0


def test_zero_gravity_leaves_a_body_where_it_started():
    with api.World(gravity=(0.0, 0.0, 0.0)) as w:
        ball = w.add_dynamic_sphere(0.5, (1.0, 2.0, 3.0))
        for _ in range(60):
            w.step(1.0 / 60.0, 4)
        assert np.allclose(w.body_position(ball), [1.0, 2.0, 3.0], atol=1e-5)


def test_bodies_go_to_sleep_once_settled():
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        ball = w.add_dynamic_sphere(0.4, (0.0, 0.0, 2.0))
        for _ in range(300):
            w.step(1.0 / 60.0, 4)
        assert not w.body_is_awake(ball)


def test_world_is_destroyed_on_context_exit():
    with api.World() as w:
        assert w.is_valid()
    assert not w.is_valid()


def test_destroy_is_idempotent():
    w = api.World()
    w.destroy()
    w.destroy()
    assert not w.is_valid()


def test_a_stack_of_boxes_stays_up():
    """Exercises the hull path and the contact solver together."""
    with api.World(gravity=(0.0, 0.0, -10.0)) as w:
        w.add_ground()
        boxes = [w.add_box((0.5, 0.5, 0.5), (0.0, 0.0, 0.5 + i * 1.01), dynamic=True)
                 for i in range(4)]
        for _ in range(300):
            w.step(1.0 / 60.0, 4)
        z = api.positions_of(w.snapshots(boxes))[:, 2]
        assert np.all(z > 0.0), f"the stack fell through the ground: {z}"
        assert np.all(np.diff(z) > 0.5), f"the stack collapsed: {z}"
