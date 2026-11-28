from robot_control.pid import PID


def test_p_only():
    pid = PID(kp=2.0, ki=0.0, kd=0.0, out_min=-10, out_max=10)
    assert pid.update(setpoint=5.0, measurement=3.0, dt=0.1) == 4.0


def test_output_clamped():
    pid = PID(kp=100.0, ki=0.0, kd=0.0, out_min=-1, out_max=1)
    assert pid.update(10.0, 0.0, 0.1) == 1.0
    assert pid.update(-10.0, 0.0, 0.1) == -1.0
