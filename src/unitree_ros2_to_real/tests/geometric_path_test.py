## @file geometric_path_test.py
# @brief Candidate grid fidelity and explicit counterexample to naive thinning.
"""Candidate grid fidelity and explicit counterexample to naive thinning."""
import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.geometric_path import geometric_polyline,geometric_samples


## @brief Verify that duration changes do not change geometric grid.
def test_duration_changes_do_not_change_geometric_grid():
    grids=[]
    for count in (451,1801):
        phase=np.linspace(0,1,count);blend=10*phase**3-15*phase**4+6*phase**5
        commands=blend[:,None]*np.array([.4,-.3,.1,0,0,0,0])
        grid,nodes=geometric_samples(commands)
        assert nodes==2
        assert np.max(np.abs(np.diff(grid,axis=0)))<=.005+1e-15
        grids.append(grid)
    np.testing.assert_array_equal(*grids)


## @brief Verify that corners gripper motion and reversal are preserved.
def test_corners_gripper_motion_and_reversal_are_preserved():
    points=np.array([[0]*7,[.1,0,0,0,0,0,0],[.2,0,0,0,0,0,0],
                     [.1,0,0,0,0,0,0],[.1,.1,0,0,0,0,0],[.1,.1,0,0,0,0,.1]])
    path=geometric_polyline(points)
    for corner in points[[0,2,3,4,5]]:
        assert any(np.array_equal(corner,p) for p in path)
    grid,_=geometric_samples(points)
    assert np.max(np.abs(np.diff(grid,axis=0)))<=.005+1e-15


## @brief Verify that equal step does not prove collision equivalence.
def test_equal_step_does_not_prove_collision_equivalence():
    # The old grid contains an interior contact absent from the new grid.
    # This is why the candidate sampler is not wired into physical execution.
    p=np.zeros((3,7));p[:,0]=[0,.002,.004]
    grid,_=geometric_samples(p)
    contact=lambda q:abs(q[0]-.002)<.0001
    assert any(contact(q) for q in p)
    assert not any(contact(q) for q in grid)


## @brief Verify that invalid data and cancellation.
def test_invalid_data_and_cancellation():
    with pytest.raises(ValueError):geometric_samples([[float('nan')]*7]*2)
    with pytest.raises(ValueError):geometric_samples([[0]*7]*2,0)
    ## @brief Supply the synthetic cancel behavior used by this regression fixture; delegates to
    #   `RuntimeError`.
    # @throws RuntimeError when `cancelled`.
    def cancel():raise RuntimeError('cancelled')
    with pytest.raises(RuntimeError,match='cancelled'):
        geometric_samples([[0]*7]*2,cancel_check=cancel)
