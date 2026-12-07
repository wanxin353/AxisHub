import math
import time
import unittest
from unittest.mock import patch

from robot_arm.config import RobotConfig
from robot_arm.controller import Controller


def wait_for(predicate, timeout=3.0):
    deadline = time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("timed out waiting for controller state")


class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(RobotConfig.default())
        self.c.connect_controller(True)
        wait_for(lambda:self.c.snapshot()["connected"])

    def tearDown(self):
        self.c.shutdown()

    def enable(self):
        self.c.enable_all()
        wait_for(lambda:all(s["enabled"] for s in self.c.snapshot()["axes"]))

    def test_disabled_motion_rejected(self):
        self.c.move_joint(0,1,2)
        time.sleep(0.15)
        self.assertFalse(self.c.snapshot()["busy"])
        self.assertEqual(self.c.snapshot()["axes"][0]["joint_deg"],0)

    def test_six_ratios_end_at_correct_motor_angles(self):
        self.enable()
        targets = [0.5,-0.5,0.4,-0.4,0.3,-0.3]
        self.c.move_all(targets,2)
        wait_for(lambda:self.c.snapshot()["busy"])
        wait_for(lambda:not self.c.snapshot()["busy"])
        for s,q,ratio in zip(self.c.snapshot()["axes"],targets,[10,100,50,50,25,10]):
            self.assertAlmostEqual(s["joint_deg"],q,places=5)
            self.assertAlmostEqual(s["motor_deg"],q*ratio,places=5)

    def test_stop_holds_torque_and_discards_queued_motion(self):
        self.enable()
        self.c.move_all([20]*6,2)
        wait_for(lambda:self.c.snapshot()["busy"])
        time.sleep(0.12)
        self.c.move_joint(0,-10,2)
        self.c.stop()
        wait_for(lambda:not self.c.snapshot()["busy"])
        q = self.c.snapshot()["axes"][0]["joint_deg"]
        self.c.move_joint(0,10,2)
        time.sleep(0.15)
        state = self.c.snapshot()
        self.assertTrue(state["latched"])
        self.assertTrue(all(s["enabled"] for s in state["axes"]))
        self.assertAlmostEqual(state["axes"][0]["joint_deg"],q)
        self.c.reset_stop()
        wait_for(lambda:not self.c.snapshot()["latched"])
        time.sleep(0.15)
        self.assertAlmostEqual(self.c.snapshot()["axes"][0]["joint_deg"],q)

    def test_all_targets_validated_before_any_motion(self):
        self.enable()
        for invalid in [31,float("nan"),float("inf")]:
            self.c.move_all([1,1,1,1,1,invalid],2)
            time.sleep(0.12)
            self.assertTrue(all(s["joint_deg"]==0 for s in self.c.snapshot()["axes"]))

    def test_zero_is_offset_without_driver_position_reset(self):
        self.enable()
        self.c.move_joint(1,-0.5,2)
        wait_for(lambda:self.c.snapshot()["busy"])
        wait_for(lambda:not self.c.snapshot()["busy"])
        self.c.set_zero()
        wait_for(lambda:self.c.snapshot()["axes"][1]["joint_deg"]==0)
        self.assertAlmostEqual(self.c.config.axes[1].zero_motor_deg,-50)
        self.assertAlmostEqual(self.c.snapshot()["axes"][1]["motor_deg"],-50)

    def test_reconnect_drops_reference_until_new_session(self):
        self.c.disconnect_controller()
        wait_for(lambda:not self.c.snapshot()["connected"])
        self.assertFalse(self.c.snapshot()["referenced"])

    def test_inactive_joint_must_hold_position_during_jog(self):
        self.enable()
        with self.c._lock:
            self.c._state["axes"][5]["enabled"] = False
        self.c.move_joint(0,1,2)
        time.sleep(0.12)
        self.assertFalse(self.c.snapshot()["busy"])
        self.assertEqual(self.c.snapshot()["axes"][0]["joint_deg"],0)
        self.enable()
        self.c.move_joint(0,10,2)
        wait_for(lambda:self.c.snapshot()["busy"])
        with self.c._lock:
            self.c._state["axes"][5]["enabled"] = False
        wait_for(lambda:self.c.snapshot()["latched"])
        wait_for(lambda:not self.c.snapshot()["busy"])


class FakeTransport:
    instances = []
    reject_address = None
    moving = []

    def __init__(self,port,baudrate,**kwargs):
        self.port = port
        self.sent = []
        self.__class__.instances.append(self)

    def open(self):
        pass

    def close(self):
        pass

    def send(self,frame):
        self.sent.append(frame)

    def request(self,frame,**kwargs):
        self.sent.append(frame)
        addr,fun = frame[:2]
        if fun == 0x3B:
            return {"value":0x83,"position_scale":100}
        if fun == 0x36:
            return {"value":100.0}
        if fun == 0x35:
            return {"value":0.0}
        if fun == 0x3A:
            return {"value":3}
        if fun == 0x24:
            return {"value":24.0}
        if fun == 0xFD:
            self.__class__.moving.append(frame)
            if addr == self.reject_address:
                raise OSError("injected link failure")
        return {"status":2}


class HardwareContractTests(unittest.TestCase):
    def setUp(self):
        FakeTransport.instances = []
        FakeTransport.moving = []
        FakeTransport.reject_address = None
        config = RobotConfig.default()
        config.buses[0].port = "FAKE-A"
        self.patcher = patch("robot_arm.controller.SerialTransport",FakeTransport)
        self.patcher.start()
        self.c = Controller(config)
        self.c.connect_controller(False)
        wait_for(lambda:self.c.snapshot()["connected"])

    def tearDown(self):
        self.c.shutdown()
        self.patcher.stop()

    def reference(self):
        self.c.confirm_setup()
        wait_for(lambda:self.c.snapshot()["setup_confirmed"])
        self.c.set_zero()
        wait_for(lambda:self.c.snapshot()["referenced"])

    def test_connect_is_read_only_and_requires_reference(self):
        self.assertEqual(len(FakeTransport.instances),1)
        self.assertEqual({f[0] for f in FakeTransport.instances[0].sent},set(range(1,7)))
        self.assertTrue(all(frame[1] in (0x3B,0x36,0x35,0x3A,0x24)
            for t in FakeTransport.instances for frame in t.sent))
        self.c.move_joint(0,1,2)
        time.sleep(0.1)
        self.assertEqual(FakeTransport.moving,[])
        self.assertFalse(self.c.snapshot()["referenced"])

    def test_precision_flag_offset_direction_and_packet(self):
        self.reference()
        self.c.move_joint(1,1,2)
        wait_for(lambda:bool(FakeTransport.moving))
        packet = FakeTransport.moving[0]
        self.assertEqual(packet[0],2)
        self.assertEqual(packet[1],0xFD)
        # J2: current motor 100°, new target 100° + 1° * 100 = 200°.
        self.assertEqual(int.from_bytes(packet[9:13],"big"),20000)
        self.assertEqual(packet[13:15],bytes([1,0]))

    def test_partial_send_failure_stops_all_buses_and_latches(self):
        self.reference()
        FakeTransport.reject_address = 3
        self.c.move_all([1]*6,2)
        wait_for(lambda:self.c.snapshot()["latched"])
        wait_for(lambda:all(any(f[:2]==bytes([0,0xFE]) for f in t.sent) for t in FakeTransport.instances))
        self.assertEqual([p[0] for p in FakeTransport.moving],[1,2,3])
        self.assertFalse(self.c.snapshot()["busy"])

    def test_quantized_motion_limits_never_round_up(self):
        self.reference()
        self.c.move_all([1]*6,5)
        wait_for(lambda:len(FakeTransport.moving)==6)
        for packet,a in zip(FakeTransport.moving,self.c.config.axes):
            rpm = int.from_bytes(packet[7:9],"big")/10
            accel = int.from_bytes(packet[3:5],"big")
            self.assertLessEqual(rpm*6/a.ratio,5)
            self.assertLessEqual(accel*6/a.ratio,a.max_accel_deg_s2)


class TwoAxisTransport(FakeTransport):
    available = {1,2}

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.positions = {1:100.,2:100.}
        self.enabled = {1:False,2:False}

    def request(self,frame,**kwargs):
        addr,fun = frame[:2]
        if addr not in self.available:
            self.sent.append(frame)
            if kwargs.get("optional"):
                return None
            raise OSError("device missing")
        if fun == 0xF3:
            self.enabled[addr] = bool(frame[3])
        elif fun == 0xFD:
            self.positions[addr] = (-1 if frame[2] else 1)*int.from_bytes(frame[9:13],"big")/100
        result = super().request(frame,**kwargs)
        if fun == 0x36:
            return {"value":self.positions[addr]}
        if fun == 0x3A:
            return {"value":2|int(self.enabled[addr])}
        return result


class PartialConnectionTests(unittest.TestCase):
    def setUp(self):
        TwoAxisTransport.available = {1,2}
        TwoAxisTransport.instances = []
        TwoAxisTransport.moving = []
        TwoAxisTransport.reject_address = None
        self.patcher = patch("robot_arm.controller.SerialTransport",TwoAxisTransport)
        self.patcher.start()
        config = RobotConfig.default()
        config.buses[0].port = "FAKE-TWO"
        self.c = Controller(config)
        self.c.connect_controller(False)
        wait_for(lambda:self.c.snapshot()["connected"])

    def tearDown(self):
        self.c.shutdown()
        self.patcher.stop()

    def prepare(self):
        self.c.confirm_setup()
        wait_for(lambda:self.c.snapshot()["setup_confirmed"])
        self.c.set_zero()
        wait_for(lambda:self.c.snapshot()["referenced"])
        self.c.enable_all()
        wait_for(lambda:all(s["enabled"] for s in self.c.snapshot()["axes"][:2]))

    def test_two_axis_connection_survives_missing_four_without_stopping(self):
        s = self.c.snapshot()
        self.assertEqual([a["online"] for a in s["axes"]],[True,True,False,False,False,False])
        self.assertFalse(s["latched"])
        self.assertFalse(any(f[1] in (0xF3,0xFD,0xFE) for f in TwoAxisTransport.instances[0].sent))

    def test_zero_enable_and_group_move_only_address_connected_axes(self):
        self.prepare()
        self.assertEqual([a.zero_motor_deg for a in self.c.config.axes],[100,100,0,0,0,0])
        self.c.move_all([1,1,float("nan"),999,999,999],2)
        wait_for(lambda:len(TwoAxisTransport.moving)==2)
        wait_for(lambda:not self.c.snapshot()["busy"])
        s = self.c.snapshot()
        self.assertAlmostEqual(s["axes"][0]["joint_deg"],1)
        self.assertAlmostEqual(s["axes"][1]["joint_deg"],1)
        self.assertFalse(s["latched"])
        self.assertEqual({f[0] for f in TwoAxisTransport.instances[0].sent if f[1] in (0xF3,0xFD)},{1,2})

    def test_disconnected_single_axis_does_not_send_motion(self):
        self.prepare()
        self.c.move_joint(5,1,2)
        time.sleep(.08)
        self.assertEqual(TwoAxisTransport.moving,[])
        self.assertFalse(self.c.snapshot()["latched"])

    def test_formerly_connected_axis_loss_still_latches(self):
        self.prepare()
        TwoAxisTransport.available = {2}
        wait_for(lambda:self.c.snapshot()["latched"])
        self.assertFalse(self.c.snapshot()["referenced"])


if __name__ == "__main__":
    unittest.main()
