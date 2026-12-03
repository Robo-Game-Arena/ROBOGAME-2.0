"""Checks of the game rules, which need no camera.

    cd ~/ROBOGAME-2.0/src/arena_game && python3 -m pytest test
"""
import pytest

from arena_game.game_rules import GameRules


def test_the_fully_worked_example_from_the_rules():
    rules = GameRules()
    rules.set_selections('Blue', high_value='Green', minus_two='N2',
                         plus_one='N1')
    rules.set_selections('Red', high_value='Red', minus_two='N1',
                         plus_one='N2')
    # Where all 16 tokens lie when the match ends; four are loose.
    counts = {
        'Blue': {'Green': 2, 'Yellow': 1},
        'Red': {'Red': 2},
        'N1': {'Red': 1, 'Blue': 1},
        'N2': {'Green': 1, 'Yellow': 1},
        'N3': {'Red': 1, 'Blue': 1, 'Green': 1},
    }
    points, scores = rules.score(counts)
    assert points['Blue'] == {'Blue': 10, 'Red': 0, 'N1': 2, 'N2': -6,
                              'N3': 0}
    assert points['Red'] == {'Blue': 0, 'Red': 8, 'N1': -6, 'N2': 2,
                             'N3': 0}
    assert scores == {'Blue': 6, 'Red': 4, 'Helper': 4}


def test_the_example_team_score_from_the_slides():
    # High Value Blue, with tokens in every kind of place.
    rules = GameRules()
    rules.set_selections('Blue', high_value='Blue', minus_two='N2',
                         plus_one='N1')
    points, scores = rules.score({
        'Blue': {'Red': 1, 'Blue': 1},    # 1 x 2 + 1 x 4
        'N1': {'Green': 2, 'Blue': 1},    # 2 x 1 + 1 x 2
        'N2': {'Yellow': 1, 'Blue': 1},   # 1 x -2 + 1 x -4
        'N3': {'Red': 1, 'Blue': 1},      # 0x
        'Red': {'Green': 1, 'Blue': 1},   # The opponent's base
    })
    assert points['Blue'] == {'Blue': 6, 'N1': 4, 'N2': -6, 'N3': 0,
                              'Red': 0}
    assert scores['Blue'] == 4


def test_high_value_tokens_score_4_in_your_own_base():
    rules = GameRules()
    rules.set_selections('Red', high_value='Yellow', minus_two='N1',
                         plus_one='N2')
    points, _ = rules.score({'Red': {'Yellow': 1, 'Green': 1}})
    assert points['Red']['Red'] == 4 + 2


def test_the_helper_scores_the_lower_primary_score_even_below_zero():
    rules = GameRules()
    rules.set_selections('Blue', high_value='Red', minus_two='N1',
                         plus_one='N2')
    _, scores = rules.score({'Blue': {'Green': 6}, 'Red': {'Green': 4}})
    assert scores == {'Blue': 12, 'Red': 8, 'Helper': 8}
    _, scores = rules.score({'N1': {'Green': 3}})
    assert scores == {'Blue': -6, 'Red': 0, 'Helper': -6}
    _, scores = rules.score({'Blue': {'Green': 2}, 'Red': {'Yellow': 2}})
    assert scores == {'Blue': 4, 'Red': 4, 'Helper': 4}


def test_a_team_without_picks_scores_only_its_base():
    rules = GameRules()
    points, _ = rules.score({'Red': {'Blue': 1}, 'N1': {'Red': 2},
                             'N2': {'Red': 1}, 'N3': {'Red': 1}})
    assert points['Red'] == {'Blue': 0, 'Red': 2, 'N1': 0, 'N2': 0, 'N3': 0}


def test_picks_must_be_valid():
    rules = GameRules()
    with pytest.raises(ValueError):
        rules.set_selections('Blue', high_value='Red', minus_two='N1',
                             plus_one='N1')
    with pytest.raises(ValueError):
        rules.set_selections('Helper', high_value='Red', minus_two='N1',
                             plus_one='N2')
    with pytest.raises(ValueError):
        rules.set_selections('Blue', high_value='Pink', minus_two='N1',
                             plus_one='N2')
    assert rules.selections == {}


def test_picks_are_made_again_each_round_and_the_game_ends():
    rules = GameRules(rounds=2)
    rules.set_selections('Blue', high_value='Red', minus_two='N1',
                         plus_one='N2')
    results = rules.end_round({'Blue': {'Red': 1}})
    assert results['scores']['Blue'] == 4
    assert rules.selections == {} and rules.round == 2 and not rules.over
    rules.end_round({'Blue': {'Red': 1}})
    assert rules.over
    assert rules.totals['Blue'] == 4 + 2
