"""GAME_START_OFFSET_S (2026-12-11 Hunter): GO pressed at the 1:00 release reads as referee time 60."""
import os
from unittest import mock

from robot_bringup.game_core import GameCore


def test_default_go_is_zero():
    with mock.patch.dict(os.environ, {}, clear=False):
        os.environ.pop('GAME_START_OFFSET_S', None)
        g = GameCore([])
        assert g.start(1000.) == 1000.


def test_hunter_go_at_release_reads_60():
    with mock.patch.dict(os.environ, {'GAME_START_OFFSET_S': '60'}):
        g = GameCore([])
        assert g.start(1000.) == 940.          # now - start = 60 s of referee time at GO
        assert g.start(1010.) == 940.          # fixed once started


def test_offset_never_before_clock_zero():
    with mock.patch.dict(os.environ, {'GAME_START_OFFSET_S': '60'}):
        assert GameCore([]).start(30.) == 0.
