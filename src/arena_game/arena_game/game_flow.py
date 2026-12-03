"""Match flow of the token game: teams, phases and secret picks.

GameFlow sits between whatever drives the game and the rules in
game_rules.py. It takes commands, such as starting a match or picking a
color, and describes the game as a dictionary of plain values that a screen
can draw and a ROS 2 node can send as JSON. It knows nothing of cameras,
windows or ROS, so the same flow runs the ROS 2 game node and the
standalone game.

Teams are numbered like their robots and controllers, so Team 6 drives
robot 6. A match has three teams: the first to join plays Blue, the second
Red and the third Helper. The camera reports the tokens in each base and
neutral zone, named as in game_rules.py.

A command is a dictionary with a 'cmd' key, and is ignored unless it fits
the current phase:

    {'cmd': 'join', 'team': 6}         a team joins, before the match
    {'cmd': 'toggle_team', 'team': 6}  a team joins or leaves, before the match
    {'cmd': 'selections'}              Blue, then Red, enter their secret
                                       picks; after a match, this starts
                                       the next one, with no teams yet
    {'cmd': 'pick', 'color': 'Red'}    the entering team's High Value color
    {'cmd': 'pick', 'zone': 'N2'}      its -2x zone, then its +1x zone
    {'cmd': 'skip_selections'}         the teams left play with no picks
    {'cmd': 'start'}                   start the match once the picks are in
    {'cmd': 'end'}                     end the match early
"""
from arena_game.game_rules import (
    COLORS, NEUTRAL_ZONES, PRIMARY, SIDES, ZONES, GameRules,
    multiplier_text, zone_name)

MAX_TEAM = 9  # Teams 0 to 9, numbered like their robots
# What each primary team enters, in order. The zone it leaves out is 0x.
PICKS = ('high_value', 'minus_two', 'plus_one')


class GameFlow:
    """Runs the matches of the game from commands and zone counts."""

    def __init__(self, rounds, round_seconds, teams=(), log=print):
        self.rounds = rounds
        self.round_seconds = round_seconds
        self.log = log
        self.sides = {}  # Blue, Red and Helper to the team playing each
        for team in teams:
            self.join(team)
        self.new_game()

    @property
    def teams(self):
        return [self.sides[side] for side in SIDES if side in self.sides]

    def new_game(self):
        self.rules = GameRules(self.rounds, self.round_seconds)
        # Tokens in each base and neutral zone, kept up to date from the
        # camera.
        self.zones = {zone: {color: 0 for color in COLORS} for zone in ZONES}
        self.phase = 'between'  # between, selections, ready, playing, over
        self.entering = []  # Primary teams still to enter their picks
        self.picks = {}  # What the entering team has picked so far
        self.message = ''

    @property
    def choosing_teams(self):
        """Teams can join or leave until a match starts."""
        return self.phase == 'between' and not self.rules.results

    def join(self, team):
        """Give a team the next free side, if it can join."""
        if not 0 <= team <= MAX_TEAM or team in self.sides.values():
            return
        free = [side for side in SIDES if side not in self.sides]
        if not free:
            self.log(f'Team {team} cannot join: Blue, Red and Helper '
                     'are taken')
            return
        self.sides[free[0]] = team
        self.log(f'Team {team} joined as {free[0]}')

    def leave(self, team):
        for side, other in list(self.sides.items()):
            if other == team:
                del self.sides[side]
                self.log(f'Team {team} left')

    def set_zones(self, counts):
        """Take {zone: {color: count}} for the tokens in each zone."""
        self.zones = {zone: {color: int(counts.get(zone, {}).get(color, 0))
                             for color in COLORS}
                      for zone in ZONES}

    def command(self, command, now):
        name = command.get('cmd')
        try:
            team = int(command.get('team', -1))
        except (TypeError, ValueError):
            team = -1  # No such team, so the command is ignored
        if name in ('join', 'toggle_team') and self.choosing_teams:
            if name == 'toggle_team' and team in self.teams:
                self.leave(team)
            else:
                self.join(team)
            self.message = ''
        elif name == 'selections' and self.phase == 'over':
            # The next match, which its own teams join.
            self.sides = {}
            self.new_game()
        elif name == 'selections' and self.phase != 'playing':
            entering = [side for side in PRIMARY if side in self.sides]
            if not entering:
                self.message = 'Blue and Red need teams first'
                return
            self.rules.clear_selections()
            self.entering = entering
            self.picks = {}
            self.message = ''
            self.phase = 'selections'
        elif name == 'pick' and self.phase == 'selections':
            self.pick(command)
        elif name == 'skip_selections' and self.phase == 'selections':
            self.entering = []
            self.picks = {}
            self.phase = 'ready'
        elif name == 'start' and self.phase == 'ready':
            self.rules.start_round(now)
            self.phase = 'playing'
            self.log(f'Round {self.rules.round} started')
        elif name == 'end' and self.phase == 'playing':
            self.end_round()

    def pick(self, command):
        """Take the entering team's High Value color, then its zones."""
        step = PICKS[len(self.picks)]
        if step == 'high_value':
            choice = command.get('color')
            if choice not in COLORS:
                return
        else:
            choice = command.get('zone')
            if choice not in NEUTRAL_ZONES:
                return
            if step == 'plus_one' and choice == self.picks['minus_two']:
                self.message = 'Pick a different zone for +1x than for -2x'
                return
        self.picks[step] = choice
        self.message = ''
        if len(self.picks) < len(PICKS):
            return

        side = self.entering[0]
        self.rules.set_selections(side, **self.picks)
        self.log(f'Team {self.sides[side]} ({side}) picks set')
        self.entering.pop(0)
        self.picks = {}
        if not self.entering:
            self.phase = 'ready'

    def tick(self, now):
        if self.phase == 'playing' and self.rules.time_left(now) <= 0:
            self.end_round()

    def end_round(self):
        results = self.rules.end_round(self.zones)
        self.phase = 'over' if self.rules.over else 'between'
        self.log(f'Round {results["round"]} results')
        for side in SIDES:
            line = (f'  {side}, Team {self.sides.get(side, "-")}: '
                    f'{results["scores"][side]} points')
            picks = results['selections'].get(side)
            if picks:
                zones = ', '.join(f'{zone} {multiplier_text(m)}'
                                  for zone, m in picks['zones'].items())
                line += f'; High Value {picks["high_value"]}, {zones}'
            self.log(line)
        for zone in ZONES:
            tokens = ', '.join(f'{count} {color}' for color, count
                               in results['counts'][zone].items() if count)
            self.log(f'  {zone_name(zone)}: {tokens or "no tokens"}')

    def state(self, now):
        """Describe the game in plain values that survive a trip through
        JSON. Teams' picks appear only in the results of a finished round,
        so the state can be shown on screen while a match is played."""
        rules = self.rules
        entering = None
        if self.phase == 'selections' and self.entering:
            side = self.entering[0]
            entering = {'side': side, 'team': self.sides.get(side),
                        'pick': PICKS[len(self.picks)]}
        results = None
        if rules.results:
            last = rules.results[-1]
            results = {key: last[key] for key in
                       ('round', 'counts', 'points', 'scores', 'selections')}
        return {
            'phase': self.phase,
            'sides': dict(self.sides),
            'teams': self.teams,
            'choosing_teams': self.choosing_teams,
            'round': rules.round,
            'rounds': rules.rounds,
            'time_left': rules.time_left(now),
            'totals': dict(rules.totals),
            'zones': {zone: dict(counts)
                      for zone, counts in self.zones.items()},
            'entering': entering,
            'selections_done': [side for side in PRIMARY
                                if side in rules.selections],
            'message': self.message,
            'results': results,
        }
