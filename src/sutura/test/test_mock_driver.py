from sutura.drivers.mock_driver import MockArmDriver

HOME = [0.0, 0.3, -1.3, 0.0, 0.0, 0.0]


def test_move_to_home_goes_to_the_vendor_home_pose():
    driver = MockArmDriver()
    assert driver.connect()
    assert driver.set_joint_positions([0.5, 0.0, -1.0, 0.1, 0.1, 0.1])
    assert driver.move_to_home() is True
    assert driver.get_joint_positions() == HOME


def test_move_to_home_refused_when_disconnected():
    driver = MockArmDriver()
    assert driver.move_to_home() is False
    assert driver.get_joint_positions() == [0.0] * 6


def test_move_to_home_refused_when_the_mock_does_not_have_six_joints():
    driver = MockArmDriver(num_joints=3)
    driver.connect()
    assert driver.move_to_home() is False


def test_mock_still_has_no_latch_of_its_own():
    # The node owns the emergency stop latch (DRIVER-04); the mock must not hide a regression.
    driver = MockArmDriver()
    assert not hasattr(driver, 'estop_latched')
    assert not hasattr(driver, 'reset_emergency_stop')
