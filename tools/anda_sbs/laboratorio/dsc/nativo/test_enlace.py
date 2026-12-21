"""Desde dsc/ ejecutar python3 -B -m unittest nativo.test_enlace."""
import unittest
from unittest.mock import patch, call
from . import enlace, paquetes


class TestEnlace(unittest.TestCase):
    def test_table(self):
        for req, reg in [(32, 0x07800b41), (31, 0x0f000b01),
                         (22, 0x0b400b41), (21, 0x16800b01)]:
            with patch.object(enlace, "arm") as arm, patch.object(enlace, "check") as check:
                with enlace.transition(*divmod(req, 10)):
                    pass
                self.assertEqual(check.call_args_list, [call(0), call(reg)])
                self.assertEqual(arm.call_args_list, [call(req), call(0)])

    def test_wrong_register(self):
        with patch.object(enlace, "arm") as arm, patch.object(
                enlace.subprocess, "check_output", side_effect=[b"0", b"2816"]):
            with self.assertRaises(RuntimeError):
                with enlace.transition(3, 2):
                    pass
            arm.assert_called_with(0)

    def test_interrupted(self):
        with patch.object(enlace, "arm") as arm, patch.object(enlace, "check"):
            with self.assertRaises(KeyboardInterrupt):
                with enlace.transition(3, 2):
                    raise KeyboardInterrupt()
            arm.assert_called_with(0)

    def test_busy(self):
        with patch.object(enlace, "arm") as arm, patch.object(
                enlace.subprocess, "check_output", return_value=b"1"):
            with self.assertRaises(RuntimeError):
                with enlace.transition(3, 2):
                    self.fail()
            arm.assert_not_called()

    def test_bad_data(self):
        with patch.object(paquetes.Path, "read_bytes", return_value=b"DSCF"):
            with self.assertRaises(ValueError):
                paquetes.frame(".", 3)
        with self.assertRaises(ValueError):
            paquetes.control(3, 4)
