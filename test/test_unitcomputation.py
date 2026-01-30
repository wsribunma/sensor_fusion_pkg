import math
from sensor_fusion_pkg.fused_data import depth_to_vz_meas

def test_depth_vz_meas_positve_down_to_vz_up():
    '''
    Test conversion from depth sensor reading (positive down) to vertical velocity vz (positive up)
    [ depth is +down ,  vz is +up ]

    Scenarios:
        depth: 3.0 m to 5.0 m in 2.0 s  -->  vz = -1.0 m/s
    '''
    vz = depth_to_vz_meas(depth_curr=5.0, depth_prev=3.0, dt=2.0)
    assert math.isclose(vz, -1.0, abs_tol=1e-6)

def test_depth_to_vz_meas_dt_zero_returns_zero():
    '''
    Test that depth_to_vz_meas returns 0.0 vz when dt is zero
    '''
    vz = depth_to_vz_meas(depth_curr=5.0, depth_prev=3.0, dt=0.0)
    assert vz == 0.0

