"""Checks of the match flow: teams, secret picks and scoring, with no camera.

    cd ~/ROBOGAME-2.0/src/arena_game && python3 -m pytest test
"""
import json

from arena_game.game_flow import GameFlow
from arena_game.game_rules import COLORS

# Every token where it lies at the end of the worked example in the rules.
WORKED_EXAMPLE = {
    'Blue': {'Green': 2, 'Yellow': 1},
    'Red': {'Red': 2},
    'N1': {'Red': 1, 'Blue': 1},
    'N2': {'Green': 1, 'Yellow': 1},
    'N3': {'Red': 1, 'Blue': 1, 'Green': 1},
}


def flow_with(*teams, rounds=1):
    return GameFlow(rounds, 330, teams, log=lambda text: None)


def enter(flow, *picks):
    for pick in picks:
        kind = 'color' if pick in COLORS else 'zone'
        flow.command({'cmd': 'pick', kind: pick}, 0)


def test_teams_play_blue_red_then_helper_in_the_order_they_join():
    flow = flow_with()
    for team in (4, 1, 6, 2):
        flow.command({'cmd': 'join', 'team': team}, 0)
    assert flow.sides == {'Blue': 4, 'Red': 1, 'Helper': 6}
    flow.command({'cmd': 'toggle_team', 'team': 4}, 0)
    flow.command({'cmd': 'toggle_team', 'team': 2}, 0)
    assert flow.sides == {'Blue': 2, 'Red': 1, 'Helper': 6}


def test_blue_then_red_enter_their_picks():
    flow = flow_with(1, 2, 3)
    flow.command({'cmd': 'selections'}, 0)
    assert flow.state(0)['entering'] == {
        'side': 'Blue', 'team': 1, 'pick': 'high_value'}
    enter(flow, 'Green', 'N2', 'N1')
    assert flow.state(0)['entering']['side'] == 'Red'
    enter(flow, 'Red', 'N1', 'N2')
    assert flow.phase == 'ready'
    assert flow.rules.selections['Blue'] == {
        'high_value': 'Green', 'zones': {'N1': 1, 'N2': -2, 'N3': 0}}
    # The picks stay out of the state shown on screen until the match ends.
    state = flow.state(0)
    assert state['results'] is None
    assert 'high_value' not in json.dumps(state)


def test_the_plus_one_zone_cannot_be_the_minus_two_zone():
    flow = flow_with(1, 2)
    flow.command({'cmd': 'selections'}, 0)
    enter(flow, 'Green', 'N2', 'N2')
    assert flow.message
    assert flow.state(0)['entering']['pick'] == 'plus_one'
    enter(flow, 'N3')
    assert flow.state(0)['entering']['side'] == 'Red'
    assert not flow.message


def test_a_pick_of_the_wrong_kind_is_ignored():
    flow = flow_with(1, 2)
    flow.command({'cmd': 'selections'}, 0)
    enter(flow, 'N1')  # A zone, while the High Value color is wanted
    assert flow.state(0)['entering']['pick'] == 'high_value'


def test_picks_need_a_blue_or_red_team():
    flow = flow_with()
    flow.command({'cmd': 'selections'}, 0)
    assert flow.phase == 'between' and flow.message
    flow.command({'cmd': 'join', 'team': 5}, 0)
    assert not flow.message


def test_the_match_scores_the_tokens_when_time_runs_out():
    flow = flow_with(1, 2, 3)
    flow.command({'cmd': 'selections'}, 0)
    enter(flow, 'Green', 'N2', 'N1', 'Red', 'N1', 'N2')
    flow.command({'cmd': 'start'}, 100)
    flow.set_zones(WORKED_EXAMPLE)
    flow.tick(100 + 329)
    assert flow.phase == 'playing'
    flow.tick(100 + 330)
    assert flow.phase == 'over'
    results = json.loads(json.dumps(flow.state(500)))['results']
    assert results['scores'] == {'Blue': 6, 'Red': 4, 'Helper': 4}
    assert results['selections']['Red']['high_value'] == 'Red'


def test_after_a_match_n_starts_the_next_one_with_new_teams():
    flow = flow_with(1, 2, 3)
    flow.command({'cmd': 'selections'}, 0)
    flow.command({'cmd': 'skip_selections'}, 0)
    flow.command({'cmd': 'start'}, 0)
    flow.command({'cmd': 'end'}, 10)
    assert flow.phase == 'over'
    flow.command({'cmd': 'join', 'team': 4}, 15)  # Too late for this one
    assert flow.sides == {'Blue': 1, 'Red': 2, 'Helper': 3}
    flow.command({'cmd': 'selections'}, 20)
    assert flow.sides == {} and flow.choosing_teams
    assert flow.rules.results == []


def test_rounds_after_the_first_keep_the_teams():
    flow = flow_with(1, 2, 3, rounds=2)
    for _ in range(2):
        flow.command({'cmd': 'selections'}, 0)
        enter(flow, 'Green', 'N2', 'N1', 'Red', 'N1', 'N2')
        flow.command({'cmd': 'start'}, 0)
        flow.set_zones(WORKED_EXAMPLE)
        flow.command({'cmd': 'end'}, 10)
    assert flow.phase == 'over'
    assert flow.sides == {'Blue': 1, 'Red': 2, 'Helper': 3}
    assert flow.rules.totals == {'Blue': 12, 'Red': 8, 'Helper': 8}
