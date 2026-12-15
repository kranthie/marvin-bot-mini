"""Unbonded print interfaces must not share nodes, stiffness or averaged stress."""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cad import fea  # noqa: E402


def test_unbonded_mesh_keeps_coincident_nodes_separate(monkeypatch):
    nodes = np.vstack((np.zeros(3), np.eye(3)))
    tets = np.arange(4)[None, :]

    def two_tets(sign, size):
        return nodes * [1, 1, sign], tets

    parts = [SimpleNamespace(solid=i) for i in (1, -1)]
    monkeypatch.setattr(fea, "mesh_solid", two_tets)
    xyz, cells, owners = fea.separate_meshes(parts, 2.0)
    np.testing.assert_array_equal(owners, [0, 1])
    assert len(xyz) == 8 and len(np.unique(xyz, axis=0)) == 5
    assert not set(cells[0]).intersection(cells[1])
    np.testing.assert_array_equal(xyz[cells[:, 3], 2], [1, -1])


def test_no_stress_smoothing_across_split():
    pytest.importorskip("scipy")
    xyz = np.array([[0, 0, 0], [0, 0, 0.1], [0, 0, 0.2]])
    model = SimpleNamespace(
        separate=True,
        mesh=SimpleNamespace(facets=np.arange(3)[None, :]),
        facets=np.arange(3),
        node_piece=np.array([0, 0, 1]),
        piece=np.array([0, 0, 1]),
        fc=xyz,
        volumes=lambda: np.ones(3),
        centroids=lambda: xyz,
    )
    result = fea.Model.smooth(model, np.array([3.0, 5.0, 80.0]))
    np.testing.assert_allclose(result, [4.0, 4.0, 80.0])


def test_follower_transmits_no_shaft_torque():
    """Two sets of springs connect a rigid loaded plate to drive and follower."""
    sparse = pytest.importorskip("scipy.sparse")
    drive = fea.Patch("face", (0, 0, 0), (0, 0, 1), role="horn")
    follower = fea.Patch("face", (0, 0, 2), (0, 0, 1), role="bearing")
    load = fea.Patch("face", (0, 0, 1), (0, 0, 1), role="case")
    ring = np.array([[1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0]], float)
    # Each side has four support nodes and four load nodes. All eight load
    # nodes follow the same plate, with separate indices at coincident points.
    xyz = np.concatenate([ring + [0, 0, z] for z in (0, 2, 1, 1)])
    piece = np.tile(np.repeat(np.arange(2), 4), 2)
    dofs = np.arange(48).reshape(16, 3)

    def patches(items):
        mask = np.repeat([drive in items, follower in items, load in items, load in items], 4)
        return dofs[mask], mask

    springs = sparse.kron([[1, -1], [-1, 1]], sparse.eye(24), format="csr")
    model = SimpleNamespace(
        separate=True,
        K=springs,
        basis=SimpleNamespace(doflocs=np.repeat(xyz.T, 3, axis=1)),
        mesh=SimpleNamespace(facets=np.arange(16)[None, :]),
        facets=np.arange(16),
        node_piece=piece,
        piece=piece,
        _patch_dofs=patches,
        _report=lambda u, mask: u,
        _direct=sparse.linalg.spsolve,
    )
    u = fea.Model.solve(model, [drive, follower], [load], np.zeros(3), [0, 0, 12], load.centre)
    reactions = (springs @ u).reshape(-1, 3)
    torque = np.cross(xyz, reactions)[:, 2]
    assert torque[:4].sum() == pytest.approx(-12)
    assert torque[4:8].sum() == pytest.approx(0, abs=1e-9)
    assert np.max(np.abs(u[dofs[4:8]])) > 0


@pytest.mark.parametrize("missing", ["load", "support"])
def test_unbonded_print_cannot_be_unrestrained_or_unloaded(missing):
    pytest.importorskip("scipy")
    model = SimpleNamespace(
        separate=True,
        mesh=SimpleNamespace(facets=np.arange(2)[None, :]),
        facets=np.arange(2),
        node_piece=np.arange(2),
        piece=np.arange(2),
        _patch_dofs=lambda role: (np.arange(3)[None, :], np.array([True, role != missing])),
    )
    with pytest.raises(fea.AnalysisError, match="both support and load"):
        fea.Model.solve(model, "support", "load", None, None, None)


def test_knee_load_members_exclude_rails_and_optional_sidewalls():
    pytest.importorskip("trimesh")
    pytest.importorskip("manifold3d")
    from cad import fit_kit, fit_strength

    parts = fea.setup()[-1]
    checked = set()
    for host, mounts, followers in fit_kit.variants(parts):
        if host.name not in fit_strength.HOSTS:
            continue
        group = fit_strength.members(host, mounts, followers, screws_only=True)
        checked.update(p.name for p in group)
        assert all(
            patch["kind"] == "cyl" or patch["role"] != "case"
            for p in group
            for patch in p.extra["ifaces"]
        )
        assert any(p.extra["ifaces"] for p in group)
    assert checked == {"left_thigh", "left_shin", "left_ankle_pitch_cheek", "torso"}
