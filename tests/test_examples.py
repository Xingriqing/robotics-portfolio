"""Run original pure functions without initializing a camera, motors or ROS."""
import ast
import struct
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]


def functions(path, names, **env):
    source = ast.parse((ROOT / path).read_text(encoding="utf-8"))
    selected = [n for n in ast.walk(source)
                if isinstance(n, ast.FunctionDef) and n.name in names]
    assert len(selected) == len(names)
    exec(compile(ast.Module(body=selected, type_ignores=[]), path, "exec"), env)
    return SimpleNamespace(**env)


class Bench(unittest.TestCase):
    def test_ros_frame(self):
        node = functions("balance/ros2_ws/src/car_driver/car_driver/tag_task_manager.py",
                         ["send_velocity"])
        port = bytearray()
        mock = SimpleNamespace(serial_port=SimpleNamespace(write=port.extend))
        for x, z, expected in [(0.32, -0.2, -200), (-0.1, 0.04, 0), (0, 0, 0)]:
            port.clear()
            node.send_velocity(mock, x, z)
            self.assertEqual((len(port), port[0], port[-1]), (11, 123, 125))
            self.assertEqual(struct.unpack(">hhh", port[3:9]), (int(x*1000), 0, expected))
            xor = 0
            for byte in port[:10]:
                xor ^= byte
            self.assertEqual(xor, 0)

    def test_ball_frame(self):
        link = functions("electronics/2026/orange_pi_ball_uart.py",
                         ["crc8_atm", "_send_frame"], struct=struct,
                         FRAME_LENGTH=8, HEADER=bytes([170, 85]), PHASE_STOP=0)
        self.assertEqual(link.crc8_atm(b"123456789"), 0xF4)
        port = bytearray()
        mock = SimpleNamespace(serial=SimpleNamespace(write=port.extend),
                               _tx_sequence=255, _phase=0)
        self.assertFalse(link._send_frame(mock, 33, -100))
        mock._phase = 1
        self.assertTrue(link._send_frame(mock, 33, -100))
        self.assertEqual(port[:7], bytes.fromhex("AA 55 21 9C FF FF 01"))
        self.assertEqual(link.crc8_atm(port[:7]), port[7])
        self.assertEqual(mock._tx_sequence, 0)

    def test_encoder_filter(self):
        for variant in ("standard", "filter"):
            io = SimpleNamespace(encoder_l=SimpleNamespace(get=lambda: 12),
                                 encoder_r=SimpleNamespace(get=lambda: 20))
            mod = functions(f"nxp/{variant}/Myfilter.py", ["Encoder_filter"],
                            global_var=SimpleNamespace(), All_Init=io, real_speed=0)
            self.assertEqual([mod.Encoder_filter(), mod.Encoder_filter()], [4, 7])

    def test_game_tree(self):
        game = functions("electronics/2024/arm/main.py",
                         ["check_winner", "is_board_full", "minimax"],
                         PLAYER_X=1, PLAYER_O=-1, EMPTY=0, print=lambda *args: None)
        board = [[1, 1, 0], [-1, -1, 0], [1, -1, 0]]
        original = [row[:] for row in board]
        self.assertEqual(game.minimax(board, True), 1)
        self.assertEqual(game.minimax(board, False), -1)
        self.assertEqual(board, original)


if __name__ == "__main__":
    unittest.main()
