import numpy as np
import pytest
from amir_compliance_control.grasp_geometry import relative_translation
from phase2_xy_evidence import shared_local_grasp_offsets


def test_both_grasps_are_bit_exact_with_the_original_separate_rotations():
    rng=np.random.default_rng(740)
    paths={name:rng.uniform(-2,2,(1000,3)) for name in ['leader','follower','object']}
    q=rng.normal(size=(1000,4));q/=np.linalg.norm(q,axis=1)[:,None]
    actual=shared_local_grasp_offsets(paths,q)
    for robot in ['leader','follower']:
        expected=np.array([relative_translation(tcp,center,orientation) for tcp,center,orientation in zip(paths[robot],paths['object'],q)])
        assert np.array_equal(actual[robot],expected)


@pytest.mark.parametrize('bad',[np.array([0.,0.,0.,0.]),np.array([0.,0.,0.,1.02]),np.array([np.nan,0.,0.,1.]),np.array([0.,0.,0.,np.inf])])
def test_invalid_payload_orientation_still_fails(bad):
    paths={name:np.zeros((1,3)) for name in ['leader','follower','object']}
    with pytest.raises(ValueError,match='quaternion'):
        shared_local_grasp_offsets(paths,bad[None,:])


@pytest.mark.parametrize('robot',['leader','follower','object'])
def test_nonfinite_measured_grasp_offsets_still_fail(robot):
    paths={name:np.zeros((1,3)) for name in ['leader','follower','object']};paths[robot][0,0]=np.nan
    with pytest.raises(ValueError,match='finite measured'):
        shared_local_grasp_offsets(paths,np.array([[0.,0.,0.,1.]]))


def test_mismatched_rows_cannot_leave_uninitialized_offsets():
    paths={name:np.zeros((2,3)) for name in ['leader','follower','object']}
    with pytest.raises(ValueError,match='matching measured'):
        shared_local_grasp_offsets(paths,np.array([[0.,0.,0.,1.]]))
