import unittest

from robot_control.protocol import (
    grip_command, parse_line, set_angle, set_auto_modes, set_calibration,
    set_fsr_calibration, set_fsr_guard, set_lidar_and_loop_config,
    set_motion_profile, set_optical_calibration, set_optical_led,
    set_slip_boost_config, set_slip_evidence_config, tare_fsr, zero_optical,
)


class ProtocolTests(unittest.TestCase):
    def test_three_point_calibration_command(self):
        self.assertEqual(set_calibration(1, 910, 1490, 2190), "CAL,1,910,1490,2190\n")

    def test_angle_command_and_ack_parsing(self):
        self.assertEqual(set_angle(0, 90), "SET,0,90\n")
        self.assertEqual(parse_line("ACKCAL,0,900,1500,2100\n"),
                         ("ACKCAL", ["0", "900", "1500", "2100"]))
        self.assertEqual(parse_line("ACK,1,90\n"), ("ACK", ["1", "90"]))

    def test_motion_profile_command(self):
        self.assertEqual(set_motion_profile(4, True, 60, 120), "MOTION,4,1,60,120\n")

    def test_fsr_and_grip_commands(self):
        self.assertEqual(
            set_fsr_calibration(0, 150, 600, 1800, True),
            "FSRCAL,0,150,600,1800,1,1\n",
        )
        self.assertEqual(
            set_fsr_calibration(2, 150, 600, 1800, False, False),
            "FSRCAL,2,150,600,1800,0,0\n",
        )
        self.assertEqual(parse_line("SYNC,2,0\n"), ("SYNC", ["2", "0"]))
        self.assertEqual(set_fsr_guard(True), "FSRGUARD,1\n")
        self.assertEqual(set_fsr_guard(False), "FSRGUARD,0\n")
        self.assertEqual(tare_fsr(), "FSRTARE\n")
        self.assertEqual(grip_command("start"), "GRIP,START\n")
        self.assertEqual(grip_command("close_hold"), "GRIP,CLOSE_HOLD\n")
        self.assertEqual(grip_command("arm"), "GRIP,ARM\n")
        self.assertEqual(grip_command("release_hold"), "GRIP,RELEASE_HOLD\n")
        self.assertEqual(grip_command("stop"), "GRIP,STOP\n")
        self.assertEqual(grip_command("reset"), "GRIP,RESET\n")
        self.assertEqual(set_slip_boost_config(800, 200), "BOOSTCAL,800,200\n")
        self.assertEqual(
            set_slip_boost_config(800, 200, 20, 1000, 2000), "BOOSTCAL,800,200,20,1000,2000\n"
        )
        self.assertEqual(
            set_slip_boost_config(800, 200, 20, 1000, 2000, 3, 50),
            "BOOSTCAL,800,200,20,1000,2000,3,50\n",
        )
        self.assertEqual(
            set_slip_boost_config(800, 200, 20, 1000, 2000, 3, 50, 10),
            "BOOSTCAL,800,200,20,1000,2000,3,50,10\n",
        )
        self.assertEqual(
            set_slip_boost_config(800, 200, 20, 1000, 2000, 3, 50, 10, 400),
            "BOOSTCAL,800,200,20,1000,2000,3,50,10,400\n",
        )
        self.assertEqual(parse_line("AUTOLOCK,1\n"), ("AUTOLOCK", ["1"]))
        self.assertEqual(parse_line("STALL,0,42\n"), ("STALL", ["0", "42"]))
        self.assertEqual(
            parse_line("FSR,10,200,650,15,205,655,0,1,2\n"),
            ("FSR", ["10", "200", "650", "15", "205", "655", "0", "1", "2"]),
        )

    def test_optical_commands_and_telemetry(self):
        self.assertEqual(set_optical_calibration(3, 0), "OPTCAL,3,0\n")
        self.assertEqual(
            set_optical_calibration(3, 0, 8, 4, 75),
            "OPTCAL,3,0,8,4,75\n",
        )
        self.assertEqual(
            set_optical_calibration(3, 0, 8, 4, 75, 120),
            "OPTCAL,3,0,8,4,75,120\n",
        )
        self.assertEqual(set_optical_led(True), "OPTLED,1\n")
        self.assertEqual(set_optical_led(False), "OPTLED,0\n")
        self.assertEqual(zero_optical(), "OPTZERO\n")
        self.assertEqual(
            parse_line("OPT,-3,7,8,40,75,1\n"),
            ("OPT", ["-3", "7", "8", "40", "75", "1"]),
        )
        self.assertEqual(
            parse_line("OPT,-3,7,8,40,75,1,62\n"),
            ("OPT", ["-3", "7", "8", "40", "75", "1", "62"]),
        )
        self.assertEqual(
            parse_line("ACKOPTCAL,3,0,8,4,75\n"),
            ("ACKOPTCAL", ["3", "0", "8", "4", "75"]),
        )

    def test_lidar_and_closed_loop_commands(self):
        self.assertEqual(
            set_lidar_and_loop_config(60, 400, 25, 1200, 45, 25),
            "LOOPCAL,60,400,25,1200,45,25,2200,14,350,45\n",
        )
        self.assertEqual(
            set_lidar_and_loop_config(60, 400, 25, 1200, 45, 25, 4500, 30, 500, 65),
            "LOOPCAL,60,400,25,1200,45,25,4500,30,500,65\n",
        )
        self.assertEqual(set_auto_modes(True, True), "AUTOMODE,1,1,1,0\n")
        self.assertEqual(set_auto_modes(True, False, True, 1), "AUTOMODE,1,0,1,1\n")
        self.assertEqual(set_auto_modes(False, False, False, 2), "AUTOMODE,0,0,0,2\n")
        self.assertEqual(set_slip_evidence_config(), "SLIPCAL,0,3,600,0\n")
        self.assertEqual(
            set_slip_evidence_config(1, 5, 1000, False),
            "SLIPCAL,1,5,1000,0\n",
        )
        self.assertEqual(
            set_slip_evidence_config(0, 3, 600, True, 40),
            "SLIPCAL,0,3,600,1,40\n",
        )
        self.assertEqual(
            set_slip_evidence_config(1, 5, 1000, False, 65),
            "SLIPCAL,1,5,1000,0,65\n",
        )
        self.assertEqual(
            parse_line("ACKSLIPCAL,1,5,1000,0\n"),
            ("ACKSLIPCAL", ["1", "5", "1000", "0"]),
        )
        self.assertEqual(
            parse_line("ACKSLIPCAL,1,5,1000,0,65\n"),
            ("ACKSLIPCAL", ["1", "5", "1000", "0", "65"]),
        )
        self.assertEqual(grip_command("release"), "GRIP,RELEASE\n")
        self.assertEqual(
            parse_line("LIDAR,45,12,1,3,200\n"),
            ("LIDAR", ["45", "12", "1", "3", "200"]),
        )
        self.assertEqual(
            parse_line("LIDAR,65,-25,1,3,100\n"),
            ("LIDAR", ["65", "-25", "1", "3", "100"]),
        )
        self.assertEqual(
            parse_line("SLIP,100,3,1,1\n"),
            ("SLIP", ["100", "3", "1", "1"]),
        )
        self.assertEqual(
            parse_line("SLIP,0,8,0,0\n"),
            ("SLIP", ["0", "8", "0", "0"]),
        )
        self.assertEqual(
            parse_line("SLIP,0,7,0,0\n"),
            ("SLIP", ["0", "7", "0", "0"]),
        )

    def test_empty_line(self):
        self.assertEqual(parse_line("\n"), ("", []))


if __name__ == "__main__":
    unittest.main()
