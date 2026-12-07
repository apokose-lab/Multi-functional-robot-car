"""Checks that robot_constants.py matches lib/RobotConstants/RobotConstants.h.

Run: python3 -m unittest discover -s python_vision -p "test_*.py"
"""

import ast
import operator
import re
import unittest
from pathlib import Path

import robot_constants

HEADER = Path(__file__).resolve().parent.parent / "lib" / "RobotConstants" / "RobotConstants.h"
_CONSTEXPR = re.compile(r"constexpr\s+float\s+(\w+)\s*=\s*([^;]+);")
_OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv}


def _evaluate(expr: str, known: dict) -> float:
    """Evaluates a constexpr initialiser made of float literals, earlier names and + - * /."""

    def walk(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return float(node.value)
        if isinstance(node, ast.Name) and node.id in known:
            return known[node.id]
        if isinstance(node, ast.BinOp) and type(node.op) in _OPS:
            return _OPS[type(node.op)](walk(node.left), walk(node.right))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
            return -walk(node.operand)
        raise ValueError(f"unsupported initialiser: {expr}")

    cleaned = re.sub(r"(\d)f\b", r"\1", expr.strip())
    return walk(ast.parse(cleaned, mode="eval").body)


def read_header_constants() -> dict:
    text = re.sub(r"//[^\n]*", "", HEADER.read_text(encoding="utf-8"))
    values = {}
    for name, expr in _CONSTEXPR.findall(text):
        values[name] = _evaluate(expr, values)
    return values


class RobotConstantsMirrorTest(unittest.TestCase):
    def test_every_python_constant_matches_the_header(self):
        header = read_header_constants()
        mirrored = {k: v for k, v in vars(robot_constants).items() if k.isupper()}
        self.assertTrue(mirrored)
        for name, value in mirrored.items():
            with self.subTest(name=name):
                self.assertIn(name, header)
                self.assertAlmostEqual(value, header[name], places=6)


if __name__ == "__main__":
    unittest.main()
