"""Provenance: is the library we loaded actually OUR fork?

b3GetVersion is hardcoded in src/core.c and reports the same value for the fork
and for stock upstream, so a version check CANNOT distinguish them -- it would
accept an upstream build that then fails on the first coupling call. What does
distinguish the fork is the coupling API, which exists in no upstream build.
"""
import ctypes

import pytest

from box3d import _ffi, _loader


def test_fork_symbols_are_the_coupling_api():
    assert set(_loader.FORK_SYMBOLS) == {
        "b3Body_GetSnapshots",
        "b3Body_ApplyImpulses",
        "b3Shape_GetGeometries",
        "b3Shape_GetClosestPoints",
    }


def test_bundled_library_loads():
    assert _loader.load() is not None


def test_only_expected_symbols_are_unresolved():
    lib = _loader.load()
    missing = _ffi.bind_all(lib)
    unexpected = [n for n in missing if n not in _ffi.EXPECTED_MISSING]
    assert unexpected == [], f"unexpectedly unresolved: {unexpected}"


def test_the_two_expected_absences_really_are_absent():
    """Not merely tolerated -- confirmed, so that if upstream ever implements
    b3World_DumpShapeBounds this test tells us instead of staying silent."""
    lib = _loader.load()
    missing = set(_ffi.bind_all(lib))
    assert missing == set(_ffi.EXPECTED_MISSING), (
        f"expected exactly {set(_ffi.EXPECTED_MISSING)}, got {missing}")


def test_provenance_passes_for_the_bundled_library():
    _loader.check_provenance(_loader.load())


def test_provenance_rejects_a_library_without_the_coupling_api():
    """The case a version check would wrongly pass."""
    class FakeUpstream:
        def __getattr__(self, name):
            if name in _loader.FORK_SYMBOLS:
                raise AttributeError(name)
            return lambda *a, **k: None

    with pytest.raises(_loader.ProvenanceError) as e:
        _loader.check_provenance(FakeUpstream())
    msg = str(e.value)
    assert "b3Body_GetSnapshots" in msg
    assert "upstream" in msg.lower()
    assert "version is no guide" in msg


def test_precision_check_passes_for_the_bundled_library():
    _loader.check_precision(_loader.load())


def test_precision_mismatch_is_detected():
    """A precision mismatch moves every position in every struct and raises
    nothing on its own, so it has to be caught at load."""
    class FakeDoublePrecision:
        def __getattr__(self, name):
            if name == "b3IsDoublePrecision":
                fn = lambda: not _ffi.GENERATED_FOR_DOUBLE_PRECISION
                fn.restype = None
                return fn
            raise AttributeError(name)

    with pytest.raises(_loader.PrecisionMismatch) as e:
        _loader.check_precision(FakeDoublePrecision())
    assert "b3Pos" in str(e.value)


def test_version_is_read_from_the_library_not_assumed():
    """It reports 0.2.0. The repository's only git tag is v0.1.0 and
    CMakeLists says 0.1.0, but src/core.c:119 returns {0, 2, 0} -- so the tag
    and the CMake version are both stale, and the library is the only honest
    source. This is why provenance is not a version check.
    """
    lib = _loader.load()
    major, minor, revision = _loader.version(lib)
    assert (major, minor, revision) == (0, 2, 0)


def test_missing_library_raises_something_actionable():
    with pytest.raises(FileNotFoundError) as e:
        _loader.load("Z:/definitely/not/here/box3d.dll")
    assert "BOX3D_LIBRARY" in str(e.value)
