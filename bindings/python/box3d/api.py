"""The ergonomic layer.

Sits ON TOP OF complete coverage in `_ffi`, never in place of it. Anything not
wrapped here is still callable directly::

    import box3d
    box3d.lib.b3World_SetGravity(world_id, box3d._ffi.b3Vec3(0, 0, -9.81))

This layer never owns the clock. The caller supplies `dt` and the substep
count, so Box3D can participate in a co-simulation alongside other solvers
rather than driving it. Timing and scheduling belong elsewhere.
"""
import ctypes

import numpy as np

from . import _ffi
from . import _loader

__all__ = ["World", "SNAPSHOT_DTYPE", "TRANSFORM_DTYPE",
           "positions_of", "quaternions_of"]

#: Small Box3D math types, expressed as flat float32 subarrays.
#:
#: np.dtype(ctypes_struct) works, but renders b3Vec3 as a NESTED dtype with
#: x/y/z members. Reading that back as an (N, 3) array is not possible without
#: a copy: the field is strided by the parent's itemsize, so .view() refuses.
#: Declaring these as subarrays instead gives a genuine (N, 3) view at the same
#: offsets and the same total size.
_FLAT = {
    "b3Vec3": (np.float32, 3),
    "b3Quat": (np.float32, 4),
    "b3Pos": (np.float32, 3),
    "b3Matrix3": (np.float32, (3, 3)),
}

_SCALAR = {
    ctypes.c_float: np.float32, ctypes.c_double: np.float64,
    ctypes.c_int: np.int32, ctypes.c_int32: np.int32, ctypes.c_uint32: np.uint32,
    ctypes.c_int64: np.int64, ctypes.c_uint64: np.uint64,
    ctypes.c_int16: np.int16, ctypes.c_uint16: np.uint16,
    ctypes.c_int8: np.int8, ctypes.c_uint8: np.uint8,
    ctypes.c_bool: np.bool_,
}


def derive_dtype(struct):
    """A numpy dtype matching a ctypes Structure, field for field.

    Offsets come from ctypes, which tests/test_box3d_abi.py has already checked
    against offsets measured by the compiler -- so this inherits that
    verification instead of restating the layout by hand, which is how a
    hand-written dtype silently goes stale when a struct changes.
    """
    names, formats, offsets = [], [], []
    for fname, ftype in ((f[0], f[1]) for f in struct._fields_):
        flat = _FLAT.get(getattr(ftype, "__name__", ""))
        if flat is not None:
            fmt = flat
        elif ftype in _SCALAR:
            fmt = _SCALAR[ftype]
        else:
            fmt = np.dtype((np.uint8, ctypes.sizeof(ftype)))   # opaque bytes
        names.append(fname)
        formats.append(fmt)
        offsets.append(getattr(struct, fname).offset)

    dt = np.dtype({"names": names, "formats": formats, "offsets": offsets,
                   "itemsize": ctypes.sizeof(struct)})
    assert dt.itemsize == ctypes.sizeof(struct), (
        f"{struct.__name__}: derived dtype {dt.itemsize} != ctypes "
        f"{ctypes.sizeof(struct)}")
    return dt


#: numpy views, derived rather than hand-written.
SNAPSHOT_DTYPE = derive_dtype(_ffi.b3BodySnapshot)

#: b3WorldTransform is an alias of b3Transform unless the library was built
#: with BOX3D_DOUBLE_PRECISION, so the write path uses b3Transform directly.
TRANSFORM_DTYPE = derive_dtype(_ffi.b3Transform)


def _vec3_view(arr, field):
    """An (N, 3) float32 view of a vector field. No copy."""
    return arr[field]


def positions_of(snapshots):
    """(N, 3) float32 view of body origins.

    Note these are float32: b3Pos is `typedef b3Vec3 b3Pos` unless the library
    was built with BOX3D_DOUBLE_PRECISION.
    """
    return _vec3_view(snapshots, "origin")


def quaternions_of(snapshots):
    """(N, 4) float32 view of body rotations, in Box3D's **xyzw** order.

    Box3D stores b3Quat as {b3Vec3 v; float s;}, which is xyzw -- the same as
    Warp and the OPPOSITE of Blender's wxyz. No swizzle is applied here on
    purpose: the conversion belongs at the host boundary where it can be seen
    and tested, not hidden in an accessor.
    """
    return snapshots["rotation"]


class World:
    """A Box3D world. Use as a context manager.

        with World(gravity=(0, 0, -9.81)) as w:
            ball = w.add_dynamic_sphere(0.5, (0, 0, 5))
            w.step(1 / 60)
    """

    def __init__(self, gravity=(0.0, 0.0, -9.81), worker_count: int = 1):
        lib = _lib()
        self._lib = lib
        # workerCount stays 1 by default. b3World_Step is multi-threaded, and a
        # Python callback invoked from a Box3D worker thread is a GIL hazard,
        # so anything installing a Python callback must keep this at 1.
        self.worker_count = worker_count

        d = lib.b3DefaultWorldDef()
        d.gravity = _ffi.b3Vec3(*(float(g) for g in gravity))
        if hasattr(d, "workerCount"):
            d.workerCount = int(worker_count)
        self._id = lib.b3CreateWorld(ctypes.byref(d))
        self._buf = None
        self._ids = None
        self._xf = None

    # -- lifecycle ------------------------------------------------------

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.destroy()
        return False

    @property
    def id(self):
        return self._id

    def is_valid(self) -> bool:
        return self._id is not None and bool(self._lib.b3World_IsValid(self._id))

    def destroy(self):
        if self._id is not None:
            self._lib.b3DestroyWorld(self._id)
            self._id = None

    def step(self, dt: float, substeps: int = 4) -> None:
        """Advance by exactly `dt` seconds.

        The caller owns time. This builds no accumulator and keeps no clock.
        """
        self._lib.b3World_Step(self._id, float(dt), int(substeps))

    # -- bodies and shapes ----------------------------------------------

    def _body(self, body_type, position, rotation=None):
        d = self._lib.b3DefaultBodyDef()
        d.type = body_type
        d.position = _ffi.b3Vec3(*(float(p) for p in position))
        if rotation is not None:
            x, y, z, w = rotation          # Box3D order: xyzw
            d.rotation = _ffi.b3Quat(_ffi.b3Vec3(float(x), float(y), float(z)), float(w))
        return self._lib.b3CreateBody(self._id, ctypes.byref(d))

    def _shape_def(self, density=None, friction=None, restitution=None):
        sd = self._lib.b3DefaultShapeDef()
        if density is not None:
            sd.density = float(density)
        if friction is not None and hasattr(sd.baseMaterial, "friction"):
            sd.baseMaterial.friction = float(friction)
        if restitution is not None and hasattr(sd.baseMaterial, "restitution"):
            sd.baseMaterial.restitution = float(restitution)
        return sd

    def add_dynamic_sphere(self, radius, position, density=1.0):
        body = self._body(_ffi.b3_dynamicBody, position)
        sd = self._shape_def(density=density)
        sphere = _ffi.b3Sphere(_ffi.b3Vec3(0.0, 0.0, 0.0), float(radius))
        self._lib.b3CreateSphereShape(body, ctypes.byref(sd), ctypes.byref(sphere))
        return body

    def add_static_sphere(self, radius, position):
        body = self._body(_ffi.b3_staticBody, position)
        sd = self._shape_def()
        sphere = _ffi.b3Sphere(_ffi.b3Vec3(0.0, 0.0, 0.0), float(radius))
        self._lib.b3CreateSphereShape(body, ctypes.byref(sd), ctypes.byref(sphere))
        return body

    def add_box(self, half_extents, position, dynamic=False, density=1.0):
        """A box. `b3MakeBoxHull` returns a b3BoxHull whose `.base` is the
        b3HullData the shape constructor wants."""
        hx, hy, hz = (float(h) for h in half_extents)
        body = self._body(_ffi.b3_dynamicBody if dynamic else _ffi.b3_staticBody, position)
        sd = self._shape_def(density=density if dynamic else None)
        hull = self._lib.b3MakeBoxHull(hx, hy, hz)
        self._lib.b3CreateHullShape(body, ctypes.byref(sd), ctypes.byref(hull.base))
        return body

    def add_ground(self, half_extent=50.0, thickness=1.0, top=0.0):
        """A large static box whose top surface sits at `top`."""
        return self.add_box((half_extent, half_extent, thickness),
                            (0.0, 0.0, top - thickness))

    # -- single-body queries ---------------------------------------------

    def body_position(self, body_id):
        p = self._lib.b3Body_GetPosition(body_id)
        return np.array([p.x, p.y, p.z], dtype=np.float32)

    def body_is_awake(self, body_id) -> bool:
        return bool(self._lib.b3Body_IsAwake(body_id))

    # -- the hot path -----------------------------------------------------

    def _ensure(self, n):
        if self._buf is None or len(self._buf) < n:
            cap = max(n, 16)
            self._buf = np.zeros(cap, dtype=SNAPSHOT_DTYPE)
            self._ids = (_ffi.b3BodyId * cap)()
        return self._buf, self._ids

    def snapshots(self, body_ids):
        """Batch body state: ONE call per frame for N bodies, zero copy.

        Returns a view into a buffer this World reuses, so copy it if it must
        outlive the next call. Invalid ids come back with isValid False rather
        than raising, which is what lets a caller pass a whole scene's worth of
        ids without pre-filtering.
        """
        n = len(body_ids)
        buf, ids = self._ensure(n)
        for i, b in enumerate(body_ids):
            ids[i] = b
        self._lib.b3Body_GetSnapshots(
            ids, n, ctypes.cast(buf.ctypes.data, ctypes.POINTER(_ffi.b3BodySnapshot)))
        return buf[:n]

    def _ensure_transforms(self, n):
        if self._xf is None or len(self._xf) < n:
            self._xf = np.zeros(max(n, 16), dtype=TRANSFORM_DTYPE)
        return self._xf

    def push_transforms(self, body_ids, positions, rotations, dt, wake=True):
        """Drive N bodies toward a pose by setting velocity. ONE call per frame.

        This is the kinematic path -- the batch form of b3Body_SetTargetTransform,
        and what a host pushing animated collider poses into the solver every
        frame wants. Driving velocity is what makes contacts behave as though
        the body really moved; `teleport` leaves velocity at zero, so the solver
        sees a body that arrived without travelling and pushes nothing.

        `rotations` are xyzw, Box3D's order. Static bodies and invalid ids are
        skipped.

        Returns the number of bodies driven.
        """
        n = len(body_ids)
        _, ids = self._ensure(n)
        for i, b in enumerate(body_ids):
            ids[i] = b

        xf = self._ensure_transforms(n)
        xf["p"][:n] = np.asarray(positions, dtype=np.float32).reshape(n, 3)
        xf["q"][:n] = np.asarray(rotations, dtype=np.float32).reshape(n, 4)

        return self._lib.b3Body_SetTargetTransforms(
            ids, n, ctypes.cast(xf.ctypes.data, ctypes.POINTER(_ffi.b3Transform)),
            float(dt), bool(wake))

    def teleport(self, body_ids, positions=None, rotations=None):
        """Move N bodies without giving them velocity: the batch form of
        b3Body_SetTransform.

        For seeding or scrubbing, not animating -- see `push_transforms`.
        Passing None for either component leaves it unchanged.

        Returns the number of bodies moved.
        """
        n = len(body_ids)
        _, ids = self._ensure(n)
        for i, b in enumerate(body_ids):
            ids[i] = b

        pos_ptr = rot_ptr = None
        if positions is not None:
            p = np.ascontiguousarray(positions, dtype=np.float32).reshape(n, 3)
            self._hold_p = p                      # keep alive across the call
            pos_ptr = ctypes.cast(p.ctypes.data, ctypes.POINTER(_ffi.b3Vec3))
        if rotations is not None:
            q = np.ascontiguousarray(rotations, dtype=np.float32).reshape(n, 4)
            self._hold_q = q
            rot_ptr = ctypes.cast(q.ctypes.data, ctypes.POINTER(_ffi.b3Quat))

        return self._lib.b3Body_SetTransforms(ids, n, pos_ptr, rot_ptr)

    def set_velocities(self, body_ids, linear=None, angular=None):
        """Write velocity to N bodies at once.

        The velocity-domain counterpart of `apply_impulses`, for a coupled
        solver that integrates its own state and writes the result back rather
        than expressing it as an impulse. Either component may be None.

        Returns the number of bodies written.
        """
        n = len(body_ids)
        _, ids = self._ensure(n)
        for i, b in enumerate(body_ids):
            ids[i] = b

        lin_ptr = ang_ptr = None
        if linear is not None:
            lv = np.ascontiguousarray(linear, dtype=np.float32).reshape(n, 3)
            self._hold_lv = lv
            lin_ptr = ctypes.cast(lv.ctypes.data, ctypes.POINTER(_ffi.b3Vec3))
        if angular is not None:
            av = np.ascontiguousarray(angular, dtype=np.float32).reshape(n, 3)
            self._hold_av = av
            ang_ptr = ctypes.cast(av.ctypes.data, ctypes.POINTER(_ffi.b3Vec3))

        return self._lib.b3Body_SetVelocities(ids, n, lin_ptr, ang_ptr)

    def apply_impulses(self, body_ids, linear, angular, wake=True):
        """Batch impulse application: the mirror of `snapshots`."""
        n = len(body_ids)
        _, ids = self._ensure(n)
        for i, b in enumerate(body_ids):
            ids[i] = b
        lin = np.ascontiguousarray(linear, dtype=np.float32).reshape(n, 3)
        ang = np.ascontiguousarray(angular, dtype=np.float32).reshape(n, 3)
        return self._lib.b3Body_ApplyImpulses(
            ids, n,
            ctypes.cast(lin.ctypes.data, ctypes.POINTER(_ffi.b3Vec3)),
            ctypes.cast(ang.ctypes.data, ctypes.POINTER(_ffi.b3Vec3)),
            bool(wake))


def _lib():
    from . import _ensure
    return _ensure()
