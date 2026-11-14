"""Moteus frames must use extended CAN IDs even when their numeric ID is small."""

import unittest

from tzcan.protocols.moteus import MoteusController


class FakeTransmitter:
    def __init__(self):
        self.sent = []

    def _send_can_data(self, arbitration_id, data, **kwargs):
        self.sent.append((arbitration_id, data, kwargs))
        return True


class MoteusFrameFormatTests(unittest.TestCase):
    def test_commands_use_extended_can_fd_for_arm_ids(self):
        for servo_id in range(31, 36):
            with self.subTest(servo_id=servo_id):
                controller = MoteusController(FakeTransmitter(), servo_id=servo_id)
                commands = (
                    controller.make_query(),
                    controller.make_stop(),
                    controller.make_position(position=0.0),
                    controller.make_current(d_A=0.0, q_A=0.0),
                    controller.make_diagnostic_write(b"x"),
                )
                self.assertEqual(commands[1].arbitration_id, servo_id)
                for command in commands:
                    self.assertTrue(command.is_extended_id)
                    self.assertTrue(command.is_fd)

    def test_stop_sends_extended_can_fd_frame(self):
        transmitter = FakeTransmitter()
        controller = MoteusController(transmitter, servo_id=31)

        self.assertTrue(controller.send_stop())

        arbitration_id, _, options = transmitter.sent[0]
        self.assertEqual(arbitration_id, 31)
        self.assertTrue(options["is_ext_frame"])
        self.assertTrue(options["is_fd"])


if __name__ == "__main__":
    unittest.main()
