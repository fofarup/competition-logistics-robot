import importlib.util
from pathlib import Path

import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "main-place1.py"
SPEC = importlib.util.spec_from_file_location("main_place1", SCRIPT)
main_place1 = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(main_place1)


@pytest.mark.parametrize("value", ["123", "156", " 2 4 6 "])
def test_validate_colors_accepts_three_distinct_numbers(value):
    assert main_place1.validate_colors(value) == "".join(value.split())


@pytest.mark.parametrize("value", ["", "12", "1234", "117", "112", "abc"])
def test_validate_colors_rejects_invalid_or_duplicate_numbers(value):
    with pytest.raises(ValueError):
        main_place1.validate_colors(value)
