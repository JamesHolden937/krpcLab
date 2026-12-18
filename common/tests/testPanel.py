import unittest

from boosterland.tests.fakeksp import Connection
from common.panel import ControlPanel, TERMINATE


def make():
    conn = Connection(None)
    return conn, ControlPanel(conn, "T", "START", (1, 1, 1))


class TestTerminate(unittest.TestCase):
    def test_click_terminates(self):
        conn, gui = make()
        self.assertFalse(gui.terminate_pressed())
        conn.krpc_lab_launcher.click(TERMINATE)
        self.assertTrue(gui.terminate_pressed())
        self.assertFalse(gui.terminate_pressed())

    def test_scene_change_terminates(self):
        conn, gui = make()
        self.assertFalse(gui.terminate_pressed())
        conn.krpc_lab_launcher.scene_change()
        self.assertTrue(gui.terminate_pressed())

    def test_click_survives_dead_stream(self):
        conn, gui = make()

        def dead():
            raise OSError("stream gone")
        gui.stream = dead
        conn.krpc_lab_launcher.click(TERMINATE)
        self.assertTrue(gui.terminate_pressed())


if __name__ == "__main__":
    unittest.main()
