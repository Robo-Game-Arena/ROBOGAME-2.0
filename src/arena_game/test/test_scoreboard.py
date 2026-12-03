"""Checks that the scoreboard draws every phase of a match and maps its keys,
with no camera or window.

    cd ~/ROBOGAME-2.0/src/arena_game && python3 -m pytest test
"""
import json

from arena_game.game_flow import GameFlow
from arena_game.scoreboard import draw_panel, key_command
from arena_game.token_zones import PANEL_WIDTH, VIEW_HEIGHT


def states_of_a_match(rounds):
    """The game state at every step of a match, after a trip through JSON,
    as the scoreboard node receives it."""
    flow = GameFlow(rounds, 330, (1, 2, 3), log=lambda text: None)
    states = [flow.state(0)]  # Choosing the teams
    flow.command({'cmd': 'selections'}, 0)
    states.append(flow.state(0))  # Blue's High Value color
    for pick in ({'color': 'Green'}, {'zone': 'N2'}, {'zone': 'N2'}):
        flow.command(dict(cmd='pick', **pick), 0)
        states.append(flow.state(0))  # Blue's zones, then a repeated zone
    flow.command({'cmd': 'skip_selections'}, 0)
    states.append(flow.state(0))  # Ready
    flow.command({'cmd': 'start'}, 0)
    flow.set_zones({'Blue': {'Green': 4}, 'N1': {'Red': 3, 'Yellow': 1}})
    states.append(flow.state(5))  # Playing
    flow.command({'cmd': 'end'}, 5)
    states.append(flow.state(5))  # Between rounds, or over
    return [json.loads(json.dumps(state)) for state in states]


def test_the_panel_draws_every_phase():
    for rounds in (1, 2):
        for state in [None] + states_of_a_match(rounds):
            panel = draw_panel(state)
            assert panel.shape == (VIEW_HEIGHT, PANEL_WIDTH, 3)


def test_keys_pick_colors_and_zones_only_while_entering_picks():
    assert key_command(ord('2'), 'selections') == {'cmd': 'pick',
                                                   'zone': 'N2'}
    assert key_command(ord('g'), 'selections') == {'cmd': 'pick',
                                                   'color': 'Green'}
    assert key_command(ord('2'), 'between') == {'cmd': 'toggle_team',
                                                'team': 2}
    assert key_command(ord('2'), 'playing') is None
    assert key_command(ord('g'), 'playing') is None
    assert key_command(ord(' '), 'ready') == {'cmd': 'start'}
    assert key_command(ord('n'), 'over') == {'cmd': 'selections'}
