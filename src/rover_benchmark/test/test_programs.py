"""Every program of this package can at least be loaded: a merge once broke one unnoticed."""

import ast
import importlib
from pathlib import Path

import pytest

SETUP = Path(__file__).parents[1] / "setup.py"
PROGRAMS = sorted(
    node.value.split("=")[1].strip()
    for node in ast.walk(ast.parse(SETUP.read_text()))
    if isinstance(node, ast.Constant) and isinstance(node.value, str) and ":main" in node.value
)


@pytest.mark.parametrize("program", PROGRAMS)
def test_the_program_loads(program):
    module, function = program.split(":")
    assert callable(getattr(importlib.import_module(module), function))


def test_the_list_is_not_empty():
    assert len(PROGRAMS) > 10
