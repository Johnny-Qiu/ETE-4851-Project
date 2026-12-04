"""Events 3/4 strategy cores, re-exported from their own modules.

Evader: evader.py, Hunter: hunter.py, TradingPost: trader.py, shared types and
geometry: event_common.py. Existing `from .events import ...` imports keep working.
"""
from .event_common import (BOUND, Decision, Observation, Track, corners, distance,
                           exterior_gap, inside, wrap, zone)
from .evader import Evader
from .hunter import Hunter
from .trader import TradingPost, nearest_exit, plan_posts

__all__ = ['BOUND', 'Decision', 'Evader', 'Hunter', 'Observation', 'Track', 'TradingPost',
           'corners', 'distance', 'exterior_gap', 'inside', 'nearest_exit', 'plan_posts',
           'wrap', 'zone']
