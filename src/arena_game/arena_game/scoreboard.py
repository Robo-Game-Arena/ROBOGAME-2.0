"""The scoreboard panel, drawn from a game state, and the instructor's keys.

draw_panel() draws whatever GameFlow.state() describes, so it works the
same whether the state came straight from GameFlow or over a ROS 2 topic
as JSON. key_command() turns a key press into a GameFlow command.

Keys:
    0 to 9   before a match, add or remove that team: the first team in
             plays Blue, the second Red and the third Helper (teams can
             also join by pressing OPTIONS on their controller)
    n        Blue and Red enter their secret picks; after a match, n
             starts the next match
    r g b y  pick the High Value Token color, while entering picks
    1 2 3    pick neutral zone N1, N2 or N3, while entering picks
    space    start the match once the picks are in
    e        end the match early

While a match is played, the panel shows only how many tokens are in each
zone. Points would give the teams' secret picks away, so they appear only
once the match is over.
"""
import math

import cv2
import numpy as np

from arena_game.arena_check import label
from arena_game.game_rules import (
    COLORS, NEUTRAL_ZONES, PRIMARY, SIDES, ZONES, multiplier_text,
    zone_name)
from arena_game.token_zones import (
    CYAN, GRAY, PANEL_WIDTH, RED, SIDE_BGR, TOKEN_BGR, VIEW_HEIGHT, WHITE)

KEYS_HINT = 'l re-lock   s save   q quit'
COLOR_KEYS = {ord(color[0].lower()): color for color in COLORS}
ZONE_KEYS = {ord(zone[-1]): zone for zone in NEUTRAL_ZONES}  # 1 is N1
PROMPTS = {
    'high_value': 'press your HIGH VALUE color',
    'minus_two': 'press your -2x neutral zone',
    'plus_one': 'press your +1x neutral zone',
}


def key_command(key, phase):
    """Return the GameFlow command for a key, or None."""
    if key == ord('n'):
        return {'cmd': 'selections'}
    if phase == 'selections' and key in COLOR_KEYS:
        return {'cmd': 'pick', 'color': COLOR_KEYS[key]}
    if phase == 'selections' and key in ZONE_KEYS:
        return {'cmd': 'pick', 'zone': ZONE_KEYS[key]}
    if key == ord(' '):
        return {'cmd': 'start' if phase == 'ready' else 'skip_selections'}
    if key == ord('e'):
        return {'cmd': 'end'}
    if ord('0') <= key <= ord('9') and phase == 'between':
        return {'cmd': 'toggle_team', 'team': key - ord('0')}
    return None


def label_right(image, text, right, y, color=WHITE, scale=0.6):
    """Draw text that ends at x = right, to line up numbers."""
    width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0]
    label(image, text, (right - width, y), color, scale)


def match_title(state):
    if state['rounds'] > 1:
        return f'Round {state["round"]} of {state["rounds"]}'
    return 'Match'


def team_text(state, side):
    team = state['sides'].get(side)
    return f'Team {team}' if team is not None else 'open'


def draw_panel(state):
    panel = np.full((VIEW_HEIGHT, PANEL_WIDTH, 3), 30, np.uint8)
    if state is None:
        label(panel, 'Waiting for the game node', (20, 40), GRAY, 0.8)
    elif state['phase'] == 'selections':
        draw_selections(panel, state)
    elif state['phase'] == 'playing':
        draw_match(panel, state)
    else:
        draw_between(panel, state)
    return panel


def draw_selections(panel, state):
    side, pick = state['entering']['side'], state['entering']['pick']
    label(panel, f'{match_title(state)}: secret picks', (20, 40), WHITE,
          0.9)
    label(panel, f'{side}: {team_text(state, side)}', (20, 115),
          SIDE_BGR[side], 1.4)
    label(panel, PROMPTS[pick], (20, 165), CYAN, 0.9)
    if pick == 'high_value':
        for column, color in enumerate(COLORS):
            label(panel, color[0], (40 + 80 * column, 245),
                  TOKEN_BGR[color], 1.6)
        hint = 'It scores 2 points to every other color\'s 1'
    else:
        for column, zone in enumerate(NEUTRAL_ZONES):
            label(panel, zone, (40 + 130 * column, 245), WHITE, 1.6)
        hint = 'Keys 1, 2 and 3. The camera view shows each zone'
        if pick == 'plus_one':
            label(panel, 'The zone you leave out scores 0x', (20, 315),
                  GRAY, 0.6)
    label(panel, hint, (20, 285), GRAY, 0.6)
    label(panel, state['message'], (20, 350), RED, 0.65)
    label(panel, 'Everyone else, look away', (20, 400), GRAY, 0.7)
    done = [f'{s} ({team_text(state, s)})' for s in state['selections_done']]
    label(panel, 'Picks in: ' + (', '.join(done) or 'none yet'), (20, 450),
          WHITE, 0.65)
    label(panel, 'n starts the picks over   space skips the rest',
          (20, 770), GRAY, 0.55)


def draw_sides(panel, state, y, scale=0.7):
    """List who plays Blue, Red and Helper."""
    for row, side in enumerate(SIDES):
        team = state['sides'].get(side)
        label(panel, side, (40, y + 36 * row), SIDE_BGR[side], scale)
        label(panel, team_text(state, side), (200, y + 36 * row),
              WHITE if team is not None else GRAY, scale)


def draw_counts(panel, zones, y):
    """Draw how many tokens of each color are in each zone."""
    for column, color in enumerate(COLORS):
        label(panel, color[0], (190 + 62 * column, y), TOKEN_BGR[color], 0.7)
    for row, zone in enumerate(ZONES):
        y_row = y + 36 * (row + 1)
        label(panel, zone_name(zone), (20, y_row), WHITE, 0.7)
        for column, color in enumerate(COLORS):
            count = zones[zone][color]
            label(panel, str(count), (190 + 62 * column, y_row),
                  TOKEN_BGR[color] if count else GRAY, 0.7)


def draw_match(panel, state):
    left = math.ceil(state['time_left'])
    label(panel, match_title(state), (20, 40), WHITE, 0.9)
    label(panel, f'{left // 60}:{left % 60:02d}', (20, 125),
          RED if left <= 10 else WHITE, 2.2)
    draw_sides(panel, state, 185)
    label(panel, 'Tokens', (20, 330), WHITE, 0.7)
    draw_counts(panel, state['zones'], 330)
    label(panel, 'Points stay hidden until the match ends', (20, 560),
          GRAY, 0.6)
    label(panel, 'e ends the match early', (20, 770), GRAY, 0.55)


def draw_between(panel, state):
    if state['phase'] == 'over':
        title = 'Match over' if state['rounds'] == 1 else 'Game over'
        hint = 'n starts the next match'
    elif state['phase'] == 'ready':
        title = match_title(state)
        hint = 'Picks are in. Space starts the match'
    else:
        title = match_title(state)
        hint = 'n enters the secret picks'
    label(panel, title, (20, 40), WHITE, 0.9)
    label(panel, hint, (20, 80), CYAN, 0.7)
    in_zones = sum(sum(counts.values()) for counts in state['zones'].values())
    if in_zones and state['phase'] != 'over':
        label(panel, f'{in_zones} tokens in bases or zones, clear them '
              'before starting', (20, 112), RED, 0.6)
    label(panel, state['message'], (20, 140), RED, 0.6)

    if state['choosing_teams']:
        label(panel, 'Who is playing?', (20, 185), WHITE, 0.75)
        draw_sides(panel, state, 225)
        label(panel, 'Press OPTIONS on a controller to join,', (20, 365),
              CYAN, 0.65)
        label(panel, 'or press a team number here to add or remove it',
              (20, 395), CYAN, 0.65)
        label(panel, 'Teams take Blue, then Red, then Helper', (20, 435),
              GRAY, 0.6)
    elif state['results']:
        draw_results(panel, state)
    else:
        draw_sides(panel, state, 185)


def draw_results(panel, state):
    results = state['results']
    rounds = state['rounds']
    title = 'Scores' if rounds == 1 else f'Round {results["round"]} scores'
    label(panel, title, (20, 170), WHITE, 0.75)
    for row, side in enumerate(SIDES):
        y = 210 + 40 * row
        label(panel, side, (40, y), SIDE_BGR[side], 0.9)
        label(panel, team_text(state, side), (200, y), WHITE, 0.9)
        label_right(panel, str(results['scores'][side]), 560, y, WHITE, 0.9)
    label(panel, 'Helper scores the lower of Blue and Red', (40, 320), GRAY,
          0.55)

    # Where the points came from, as in the worked example in the rules.
    y = 370
    label(panel, 'Tokens', (160, y), GRAY, 0.55)
    label_right(panel, 'Blue', 480, y, SIDE_BGR['Blue'], 0.6)
    label_right(panel, 'Red', 570, y, SIDE_BGR['Red'], 0.6)
    for zone in ZONES:
        y += 30
        label(panel, zone_name(zone), (20, y), WHITE, 0.6)
        x = 160
        for color in COLORS:
            count = results['counts'][zone][color]
            if count:
                label(panel, f'{color[0]}{count}', (x, y), TOKEN_BGR[color],
                      0.6)
                x += 55
        for side, right in zip(PRIMARY, (480, 570)):
            label_right(panel, str(results['points'][side][zone]), right, y)

    y += 45
    for side in PRIMARY:
        picks = results['selections'].get(side)
        if picks:
            zones = '  '.join(f'{zone} {multiplier_text(m)}'
                              for zone, m in picks['zones'].items())
            text = f'{side}: High Value {picks["high_value"]}   {zones}'
        else:
            text = f'{side}: no picks'
        label(panel, text, (20, y), GRAY, 0.55)
        y += 28

    if rounds > 1:
        totals = '   '.join(f'{side} {state["totals"][side]}'
                            for side in SIDES)
        label(panel, f'Totals   {totals}', (20, y + 30), WHITE, 0.65)
