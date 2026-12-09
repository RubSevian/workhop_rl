## @file rigid_validation_parity_test.py
# @brief Preserve transform acceptance and errors at the original tolerance boundaries.
"""Preserve transform acceptance and errors at the original tolerance boundaries."""
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from mission.transforms import rigid


## @brief Supply the synthetic reference behavior used by this regression fixture; delegates to
#   `np.asarray`.
# @param value Measured/configured value checked or projected by this helper.
# @return The computed or retained `matrix` value.
# @throws ValueError when `INVALID_TRANSFORM`.
# @throws ValueError when `INVALID_ROTATION`.
def reference(value):
    matrix=np.asarray(value,dtype=float)
    if (matrix.shape!=(4,4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3],[0,0,0,1],atol=1e-8)):
        raise ValueError('INVALID_TRANSFORM')
    rotation=matrix[:3,:3]
    if (not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-6)
            or abs(np.linalg.det(rotation)-1)>1e-6):
        raise ValueError('INVALID_ROTATION')
    return matrix


## @brief Supply the synthetic result behavior used by this regression fixture; delegates to
#   `check(value).tolist`.
# @param check Synthetic check used to exercise this fixture specified acceptance/rejection branch.
# @param value Measured/configured value checked or projected by this helper.
# @return Tuple of `'accepted'`, `check(value).tolist()`. Tuple of `'rejected'`, `str(error)`.
def result(check,value):
    try:
        return ('accepted',check(value).tolist())
    except ValueError as error:
        return ('rejected',str(error))


## @brief Check rigid validation parity contracts, including boundary and nonfinite inputs match original
#   checks, rotated and perturbed matrices match original checks.
class ValidationParityTests(unittest.TestCase):
    ## @brief Verify that boundary and nonfinite inputs match original checks.
    def test_boundary_and_nonfinite_inputs_match_original_checks(self):
        values=[np.zeros((3,3)),np.zeros((4,5)),np.eye(4).tolist()]
        for row in range(4):
            for column in range(4):
                for delta in (0.,1e-8,1e-6,1.001e-5,1.1e-5):
                    for direction in (-np.inf,np.inf):
                        matrix=np.eye(4)
                        matrix[row,column]=np.nextafter(matrix[row,column]+delta,direction)
                        values.append(matrix)
                for value in (np.nan,np.inf,-np.inf,1e300,-1e300):
                    matrix=np.eye(4);matrix[row,column]=value;values.append(matrix)
        reflected=np.eye(4);reflected[0,0]=-1;values.append(reflected)
        with np.errstate(over='ignore',invalid='ignore'):
            for index,value in enumerate(values):
                self.assertEqual(result(rigid,value),result(reference,value),index)

    ## @brief Verify that rotated and perturbed matrices match original checks.
    def test_rotated_and_perturbed_matrices_match_original_checks(self):
        rng=np.random.default_rng(20261208)
        for index in range(1000):
            matrix=np.eye(4)
            matrix[:3,:3]=Rotation.from_rotvec(rng.normal(size=3)).as_matrix()
            matrix[:3,3]=rng.normal(size=3)
            matrix[:3,:3]+=rng.normal(size=(3,3))*rng.choice([0.,1e-8,1e-6,1e-4])
            self.assertEqual(result(rigid,matrix),result(reference,matrix),index)
        matrix=np.eye(4)
        self.assertIs(rigid(matrix),matrix)


if __name__=='__main__':
    unittest.main()
