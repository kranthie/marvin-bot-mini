"""Exercise FEA diagnostics without a mesher or a sparse solver."""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cad import fea  # noqa: E402


@pytest.mark.parametrize("scale", [1e-6, 1.0, 1e3])
def test_mesh_quality_is_relative_to_edge_length(scale):
    nodes = np.vstack((np.zeros(3), np.eye(3))) * scale
    tets = np.array([[0, 1, 2, 3], [0, 2, 1, 3]])
    oriented = fea._oriented_tets(nodes, tets)
    np.testing.assert_array_equal(oriented, [[0, 1, 2, 3], [0, 1, 2, 3]])

    nodes[3] = np.array([0.3, 0.4, 1e-12]) * scale
    with pytest.raises(fea.AnalysisError, match="2 degenerate"):
        fea._oriented_tets(nodes, tets)


def test_invalid_mesh():
    with pytest.raises(fea.AnalysisError, match="empty"):
        fea._oriented_tets(np.empty((0, 3)), np.empty((0, 4), dtype=int))
    nodes = np.zeros((4, 3))
    with pytest.raises(fea.AnalysisError, match="degenerate"):
        fea._oriented_tets(nodes, np.array([[0, 1, 2, 3]]))
    nodes[0, 0] = np.nan
    with pytest.raises(fea.AnalysisError, match="non-finite"):
        fea._oriented_tets(nodes, np.array([[0, 1, 2, 3]]))


def test_nonfinite_solve_rejected_before_smoothing():
    model = SimpleNamespace(_von_mises=lambda u: np.array([np.inf]))
    with pytest.raises(fea.AnalysisError, match="non-finite displacement"):
        fea.Model._report(model, np.array([np.nan]), None)
    with pytest.raises(fea.AnalysisError, match="non-finite von Mises"):
        fea.Model._report(model, np.zeros(3), None)


def test_smoothing_rejects_oversized_neighbour_lists(monkeypatch):
    pytest.importorskip("scipy")
    centres = np.eye(3)
    model = SimpleNamespace(fc=centres, centroids=lambda: centres, volumes=lambda: np.ones(3))
    monkeypatch.setattr(fea, "MAX_SMOOTH_PAIRS", 8)
    with pytest.raises(fea.AnalysisError, match="9 smoothing neighbours"):
        fea.Model.smooth(model, np.ones(3))
    assert not hasattr(model, "_nbr")


def _run_cases(monkeypatch, raw_peak, where=False):
    class Model:
        owner = np.array([0, 0, 0])
        mesh = SimpleNamespace(p=np.eye(3, 4), t=np.tile(np.arange(4)[:, None], (1, 3)))

        def centroids(self):
            return np.diag([1.0, 2.0, 3.0])

        def solve(self, hp, lp, force, moment, about):
            if moment and raw_peak is None:
                raise ValueError("empty patch")
            # Element 0 touches a rigid patch. The highest raw and smoothed stresses on
            # the remaining elements are on different elements and under different loads.
            self.raw = np.array([2e5, 7.0, raw_peak if moment else 8.0])
            return np.array([99.0, 4.0 if moment else 5.0, 3.0]), np.array([True, False, False])

    monkeypatch.setattr(fea, "Model", lambda group, size, separate: Model())
    part = SimpleNamespace(extra={}, name="bracket", material="petg_black")
    cases = [("hand", [], [], 1, 0, None), ("torque", [], [], 0, 1, None)]
    return fea.check("link", [part], cases, SimpleNamespace(size=2, where=where, check=True))


def test_raw_peak_reported_per_case(monkeypatch, capsys):
    assert _run_cases(monkeypatch, 9.5, where=True) == 5.0
    out = capsys.readouterr().out
    assert "hand raw 8.00 MPa" in out
    assert "torque raw 9.50 MPa at (0.00, 0.00, 3.00)" in out
    assert "at (0, 2, 0)" in out


def test_smoothing_cannot_hide_extreme_stress_in_secondary_case(monkeypatch):
    with pytest.raises(fea.AnalysisError, match=r"torque raw 164704\.40 MPa.+vertices in mm"):
        _run_cases(monkeypatch, 164704.4)


def test_local_yield_warning_preserves_smoothed_factor(monkeypatch, capsys):
    assert _run_cases(monkeypatch, 25.18) == 5.0
    warning = capsys.readouterr().err
    assert "torque raw 25.18 MPa" in warning
    assert "assumed yield" in warning


def test_check_requires_all_requested_loads(monkeypatch):
    with pytest.raises(fea.AnalysisError, match="torque could not be solved"):
        _run_cases(monkeypatch, None)


def test_check_missing_link_is_not_a_pass(monkeypatch):
    monkeypatch.setattr(fea, "setup", lambda: (4.2, {}, {}, {}, []))
    monkeypatch.setattr(sys, "argv", ["fea", "--check", "--link", "missing"])
    assert fea.main() == 1
