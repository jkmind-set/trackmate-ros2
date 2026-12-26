"""Unit tests for slam.map_save (honours map name, checks return code)."""

import subprocess
import tempfile
from pathlib import Path

import pytest

from slam.map_save import resolve_map_target, save_map_cli


def test_resolve_map_target_defaults_and_sanitizes():
    with tempfile.TemporaryDirectory() as td:
        assert resolve_map_target('', maps_dir=td) == Path(td) / 'map_01'
        assert resolve_map_target('house.yaml', maps_dir=td) == Path(td) / 'house'
        assert resolve_map_target('floor_2', maps_dir=td) == Path(td) / 'floor_2'
        with pytest.raises(ValueError):
            resolve_map_target('bad name; rm -rf /', maps_dir=td)


def test_save_map_cli_honours_name_and_reports_failure():
    captured = []

    def fake_ok(cmd, **_kwargs):
        captured.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, stdout='saved', stderr='')

    def fake_fail(cmd, **_kwargs):
        return subprocess.CompletedProcess(cmd, 1, stdout='', stderr='timeout waiting for /map')

    with tempfile.TemporaryDirectory() as td:
        ok, msg = save_map_cli('living_room', maps_dir=td, run_fn=fake_ok)
        assert ok
        assert 'living_room' in msg
        assert str(Path(td) / 'living_room') in captured[0]

        ok2, msg2 = save_map_cli('living_room', maps_dir=td, run_fn=fake_fail)
        assert not ok2
        assert 'rc=1' in msg2
        assert 'timeout' in msg2
