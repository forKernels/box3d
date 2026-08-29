"""The MIT notice must ship with the binary.

Box3D is MIT, (c) 2026 Erin Catto. The licence requires the copyright and
permission notice accompany any substantial portion of the software, so
shipping box3d.dll inside a commercial add-on without it is a violation.

This is a test rather than a checklist item because an obligation that depends
on someone remembering is not met.
"""
from pathlib import Path

BIN = Path(__file__).resolve().parents[1] / "box3d" / "_bin"
REPO_LICENSE = Path(__file__).resolve().parents[3] / "LICENSE"


def test_licence_ships_beside_the_binary():
    assert (BIN / "BOX3D-LICENSE.txt").exists()


def test_licence_is_byte_identical_to_upstream():
    assert (BIN / "BOX3D-LICENSE.txt").read_bytes() == REPO_LICENSE.read_bytes()


def test_licence_retains_the_upstream_copyright():
    text = (BIN / "BOX3D-LICENSE.txt").read_text(encoding="utf-8")
    assert "MIT License" in text
    assert "Erin Catto" in text


def test_changes_file_documents_what_the_fork_changed():
    changes = BIN / "BOX3D-CHANGES.txt"
    assert changes.exists()
    text = changes.read_text(encoding="utf-8").lower()
    assert "coupling" in text
    assert "erin catto" in text


def test_a_binary_is_actually_present_to_be_licensed():
    dlls = list(BIN.rglob("box3d.dll")) + list(BIN.rglob("libbox3d.*"))
    assert dlls, "no library staged; run bindings/build_shared.sh"
