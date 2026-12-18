"""Geometric placement checks independent of the expensive native solver."""
import numpy as np
from adaptive_native_ggv import candidates, polygon_turns


def ring(speed, angles, radius=10.):
    return [dict(speed=speed,angle=a,status='verified_local_peak',
                 boundary=dict(ax=radius*np.cos(np.deg2rad(a)),
                               ay=radius*np.sin(np.deg2rad(a)))) for a in angles]


def test_circle_chord_error_and_wraparound():
    rows = ring(5.,range(0,360,45))
    proposals = candidates(rows,[5.],error=.1,max_angle=90.)
    assert len(proposals) == 8
    assert any(p['angle'] == 337.5 for p in proposals)
    assert all(.7 < p['estimated_error'] < .8 for p in proposals)
    assert candidates(rows,[5.],error=1.,max_angle=90.) == []


def test_reference_tip_drives_refinement_without_copying_endpoints():
    rows = ring(5.,[0,90,180,270],radius=1.)
    reference = ring(10.,[0,45,90,180,270],radius=1.)
    reference[1]['boundary'] = dict(ax=4.,ay=4.)
    baseline = candidates(rows,[5.],error=1.,max_angle=100.,turn_angle=181.)
    assert baseline == []
    proposals = candidates(rows+reference,[5.],error=1.,max_angle=100.,turn_angle=181.)
    tip = next(p for p in proposals if p['angle'] == 45.)
    assert tip['reference_speed'] == 10.
    assert tip['estimated_error'] > 4.
    assert len(rows) == 4


def test_missing_boundary_is_not_treated_as_collapsed_shape():
    rows = ring(5.,range(0,360,45))
    rows[0]['boundary'] = None
    rows[0]['best_feasible'] = dict(ax=0.,ay=0.)
    proposals = candidates(rows,[5.],error=100.,max_angle=90.)
    assert {p['angle'] for p in proposals} == {22.5,337.5}
    assert all('unresolved_endpoint' in p['reasons'] for p in proposals)


def test_min_spacing_prevents_unbounded_refinement():
    assert candidates(ring(5.,range(0,360,45)),[5.],min_angle=23.) == []


def test_constraint_transition_is_refined_even_with_loose_geometry_tolerance():
    rows = ring(5.,range(0,360,45))
    rows[0]['status'] = 'active_control_bound'
    proposals = candidates(rows,[5.],error=100.,max_angle=90.)
    assert {p['angle'] for p in proposals} == {22.5,337.5}
    assert all('constraint_transition' in p['reasons'] for p in proposals)


def test_sharp_vertex_refines_both_sides_without_reference():
    rows = ring(2.5,[0,90,180,270],radius=1.)
    rows[2]['boundary'] = dict(ax=-15.,ay=0.)
    proposals = candidates(rows,[2.5],error=100.,max_angle=180.,turn_angle=120.)
    assert {p['angle'] for p in proposals} == {135.,225.}
    assert all(p['corner_vertices'][0]['angle'] == 180. for p in proposals)
    assert all(p['corner_vertices'][0]['turn_deg'] > 170. for p in proposals)


def test_turn_detection_does_not_bridge_missing_vertices():
    rows = ring(2.5,[0,90,180,270],radius=1.)
    rows[1]['boundary'] = None
    turns = polygon_turns({r['angle']:r for r in rows})
    assert set(turns) == {270}
