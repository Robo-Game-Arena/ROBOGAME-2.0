"""Rules of the token game, with no camera or screen code.

These are the rules of the December 3 final game. A match has three teams.
Blue and Red are the primary teams, each with a base in one of two
diagonally opposite corners. The Helper team has no base, may move tokens
anywhere for either team, and is never told the primary teams' picks.

After inspecting the arena, Blue and Red each secretly pick:

- the neutral zone where tokens score -2x for them, the zone where they
  score +1x, and so the third zone, where they score 0x
- their High Value Token color, with a core value of 2; every other color
  has a core value of 1

When the match ends, every token scores for each primary team by where it
lies, valued with that team's own picks:

- in the team's own base: twice its core value, so 2, or 4 if High Value
- in a neutral zone: its core value times the team's multiplier there
- in the opponent's base, or anywhere else: nothing

So the same tokens in a neutral zone can score differently for Blue and
Red. The Helper team scores the lower of the Blue and Red scores.

This file only keeps the score. Whatever runs the game tells it the picks
and the tokens in each zone, and reads the results back. Here that is
game_flow.py, which runs the matches for both the ROS 2 game node and the
standalone game.
"""

COLORS = ('Red', 'Green', 'Blue', 'Yellow')
BLUE, RED, HELPER = 'Blue', 'Red', 'Helper'
PRIMARY = (BLUE, RED)  # The teams with a base and secret picks
SIDES = PRIMARY + (HELPER,)
NEUTRAL_ZONES = ('N1', 'N2', 'N3')
ZONES = PRIMARY + NEUTRAL_ZONES  # Where tokens score; bases go by team
ROUNDS = 1  # A match is one round
ROUND_SECONDS = 330  # 5:30

HIGH_VALUE, ORDINARY = 2, 1  # Core values of a token
BASE_MULTIPLIER = 2  # In the team's own base; the opponent's base gives 0
MINUS_TWO, PLUS_ONE, NO_SCORE = -2, 1, 0  # Neutral zone multipliers


def zone_name(zone):
    """Name a zone for people, as 'Blue base' or 'N2'."""
    return f'{zone} base' if zone in PRIMARY else zone


def multiplier_text(multiplier):
    """Write a multiplier as -2x, +1x or 0x."""
    return f'{multiplier:+d}x' if multiplier else '0x'


class GameRules:
    """The picks and scores of one match."""

    def __init__(self, rounds=ROUNDS, round_seconds=ROUND_SECONDS):
        self.rounds = rounds
        self.round_seconds = round_seconds
        self.round = 1  # The round being set up or played
        self.playing = False
        self.ends_at = None
        self.totals = {side: 0 for side in SIDES}
        # Blue and Red to {'high_value': color, 'zones': {zone: multiplier}}
        self.selections = {}
        self.results = []  # One entry per finished round

    @property
    def over(self):
        return len(self.results) >= self.rounds

    def clear_selections(self):
        self.selections = {}

    def set_selections(self, side, high_value, minus_two, plus_one):
        """Set a primary team's secret picks. Its third zone scores 0x."""
        if side not in PRIMARY:
            raise ValueError(f'{side} makes no picks')
        if high_value not in COLORS:
            raise ValueError(f'{high_value} is not a token color')
        if minus_two not in NEUTRAL_ZONES or plus_one not in NEUTRAL_ZONES:
            raise ValueError('Pick neutral zones N1, N2 or N3')
        if minus_two == plus_one:
            raise ValueError('The +1x zone must differ from the -2x zone')
        zones = {zone: NO_SCORE for zone in NEUTRAL_ZONES}
        zones[minus_two] = MINUS_TWO
        zones[plus_one] = PLUS_ONE
        self.selections[side] = {'high_value': high_value, 'zones': zones}

    def core_value(self, side, color):
        """A token's core value for a primary team: 2 if High Value, else 1."""
        picked = self.selections.get(side, {}).get('high_value')
        return HIGH_VALUE if color == picked else ORDINARY

    def multiplier(self, side, zone):
        """What a primary team multiplies core values by in a zone.

        A team that made no picks scores only its base.
        """
        if zone in PRIMARY:
            return BASE_MULTIPLIER if zone == side else 0
        zones = self.selections.get(side, {}).get('zones', {})
        return zones.get(zone, NO_SCORE)

    def start_round(self, now):
        self.playing = True
        self.ends_at = now + self.round_seconds

    def time_left(self, now):
        return max(0.0, self.ends_at - now) if self.playing else 0.0

    def score(self, counts):
        """Score the tokens in each zone, without ending the round.

        counts maps each zone to {color: tokens of it there}; tokens
        anywhere else score nothing. Returns each primary team's points in
        each zone, and every team's score.
        """
        points = {
            side: {zone: self.multiplier(side, zone) * sum(
                counts.get(zone, {}).get(color, 0)
                * self.core_value(side, color) for color in COLORS)
                for zone in ZONES}
            for side in PRIMARY}
        scores = {side: sum(points[side].values()) for side in PRIMARY}
        scores[HELPER] = min(scores[BLUE], scores[RED])
        return points, scores

    def end_round(self, counts):
        """Score the round from the tokens in each zone when it ends.

        Returns the round's results, which are also kept in self.results.
        """
        points, scores = self.score(counts)
        for side in SIDES:
            self.totals[side] += scores[side]
        results = {
            'round': self.round,
            'counts': {zone: {color: counts.get(zone, {}).get(color, 0)
                              for color in COLORS}
                       for zone in ZONES},
            'points': points,
            'scores': scores,
            'selections': self.selections,
        }
        self.results.append(results)

        self.playing = False
        self.selections = {}
        if not self.over:
            self.round += 1
        return results
