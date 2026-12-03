#!/usr/bin/env python3
"""Find the colored tokens on the arena, and the base or neutral zone of each.

Blue's and Red's bases are the black quarter circles in two diagonally
opposite corners, each with a tag lying square in its corner, and each
neutral zone is a tag plate on the arena: BASE_TAGS and NEUTRAL_TAGS below
say which tags. Tags in the other two corners, CORNER_TAGS, square up the
arena. The arena locks as soon as both base tags are in view, the neutral
zones are taken from their tags as it locks, and from then on red, green,
blue and yellow tokens are found by color in every frame.

A token counts as arrived in a zone once it has stayed there for half a
second, and as gone once it has been missing for two seconds, so a robot
driving over a zone does not register as tokens leaving it. Every change is
listed in the window and printed here.

Run on its own, it shows the tokens without any game:

    ros2 run arena_game token_zones

Keys: space locks the arena again after the camera or arena has moved,
s saves a snapshot, q quits.
"""
import argparse
from collections import defaultdict, deque
import os
import time

import cv2
import numpy as np

from arena_game.arena_check import (
    arena_outline, fix_corners, label, largest_tags, make_detector,
    open_camera, square_enough, stray_corners)
from arena_game.game_rules import (
    COLORS, NEUTRAL_ZONES, PRIMARY, ZONES, zone_name)

# The arena layout. After setting up the field, check the tag IDs with
#     ros2 run arena_game arena_check
# and change these two to match.
#
# The tag in each team's base. The bases are in diagonally opposite corners
# of the arena, each tag lying square in its corner, turned any way round.
# The camera finds the whole arena from these two tags, so print them the
# same size, and keep any spare copies out of view.
BASE_TAGS = {'Blue': 4, 'Red': 0}
# The tag that marks each neutral zone: the 3D printed plates.
NEUTRAL_TAGS = {'N1': 1, 'N2': 2, 'N3': 3}
# Tags for the arena's other two corners, the ones without a base: each
# lies square in its corner, cut close like the base tags. The camera's
# wide-angle lens bends the arena's sides in view, so those corners, worked
# out from the base tags alone, can be several centimetres out; a tag in
# the corner fixes that. Either corner can go without one, and a zone
# plate pushed into a corner counts as well.
CORNER_TAGS = (5, 6, 3)
# Each side of the arena, between the corners the base tags sit in.
ARENA_CM = 112.0


def check_layout():
    """Explain what is wrong if BASE_TAGS or NEUTRAL_TAGS cannot work."""
    bases = list(BASE_TAGS.values())
    zones = list(NEUTRAL_TAGS.values())
    if sorted(BASE_TAGS) != sorted(PRIMARY) or len(set(bases)) != 2:
        raise ValueError('BASE_TAGS in token_zones.py needs a different '
                         'tag for Blue and for Red')
    if (sorted(NEUTRAL_TAGS) != sorted(NEUTRAL_ZONES)
            or len(set(zones)) != len(zones) or set(zones) & set(bases)):
        raise ValueError('NEUTRAL_TAGS in token_zones.py needs a different '
                         'tag for each of N1, N2 and N3, none of them a '
                         'base tag')
    if set(CORNER_TAGS) & set(bases):
        raise ValueError('CORNER_TAGS in token_zones.py cannot include a '
                         'base tag')


check_layout()
BASE_IDS = (BASE_TAGS['Blue'], BASE_TAGS['Red'])
# Blue's corner of the arena is (0, 0) in arena centimetres, Red's opposite.
BASE_CORNERS = {'Blue': (0.0, 0.0), 'Red': (ARENA_CM, ARENA_CM)}
ARENA_POINTS = np.float32(
    [[0, 0], [ARENA_CM, 0], [ARENA_CM, ARENA_CM], [0, ARENA_CM]])
ZONE_OF_TAG = {tag: zone for zone, tag in NEUTRAL_TAGS.items()}

BASE_RADIUS_CM = 22  # The black quarter circles are 20.5 cm, plus half a token
# The detector finds the black square of a tag25h9 tag, 7 of the 9 cells
# across the printed tag. A neutral zone takes in the white border as well,
# so a token is in the zone once its middle is on the printed tag.
ZONE_SCALE = 9 / 7
# How far each corner tag reaches into its corner, as a multiple of its
# black square: a zone plate to the edge of its white border, a tag cut
# close only to its black square.
CORNER_SCALES = {tag: ZONE_SCALE if tag in ZONE_OF_TAG else 1.0
                 for tag in CORNER_TAGS}
EDGE_CM = 3  # Also look for tokens this far outside the arena

ARRIVE_S = 0.5
LEAVE_S = 2.0
LOCK_S = 1.0  # How long both base tags must stay in view to lock

# Hue, saturation and value ranges for each token color, from the old game's
# token_calibration.json with these changes:
# - Green's and yellow's saturation floors are 22, not 30 and 60. The
#   camera exposes the white board brightly, which washes these two out:
#   on 2026-12-02 a green token read saturation 27 to 45 and was missed at
#   30. Below about 15, colored fringes along the tag edges pass for green
#   tokens.
# - Blue's saturation and value floors are 60 and 80, not 15 and 12, which
#   let the dark parts of the tags through.
# - Red's low hues stop at 10, not 20, and yellow's start at 21, not 16, to
#   leave out the gold tape at the corner tags (hue 13 to 20). A token
#   touching the tape otherwise merges with it and is no longer round.
# - Every value floor is 80, not 30. The tokens read 200 or more, and the
#   camera's color noise on the black bases made phantom tokens there.
TOKEN_HSV = {
    'Red': [((0, 30, 80), (10, 255, 255)), ((160, 30, 80), (179, 255, 255))],
    'Green': [((38, 22, 80), (92, 255, 255))],
    'Blue': [((85, 60, 80), (143, 255, 255))],
    'Yellow': [((21, 22, 80), (38, 255, 255))],
}
# Token shape limits, in camera pixels at 1600x1200, where a token's radius
# is about 11 px. A token is a filled, nearly round blob.
MIN_AREA = 150
MIN_RADIUS = 6
MAX_RADIUS = 25
MIN_CIRCULARITY = 0.65
MIN_FILL = 0.55
KERNEL = np.ones((5, 5), np.uint8)

VIEW_HEIGHT = 800
PANEL_WIDTH = 600
MAX_EVENTS = 12

WHITE = (255, 255, 255)
GRAY = (150, 150, 150)
RED = (0, 0, 255)
CYAN = (255, 255, 0)
MAGENTA = (255, 0, 255)
TOKEN_BGR = {
    'Red': (60, 60, 255),
    'Green': (80, 220, 80),
    'Blue': (255, 140, 40),
    'Yellow': (0, 230, 255),
}
SIDE_BGR = {
    'Blue': (255, 140, 40),
    'Red': (60, 60, 255),
    'Helper': (120, 220, 120),
}


def find_tokens(frame, mask, roi):
    """Return (color, x, y, radius) in camera pixels for each token found."""
    x0, y0, x1, y1 = roi
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame[y0:y1, x0:x1], (5, 5), 0),
                       cv2.COLOR_BGR2HSV)
    found = []
    for color, ranges in TOKEN_HSV.items():
        in_range = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in ranges:
            in_range |= cv2.inRange(hsv, low, high)
        in_range &= mask
        in_range = cv2.morphologyEx(in_range, cv2.MORPH_OPEN, KERNEL)
        in_range = cv2.morphologyEx(in_range, cv2.MORPH_CLOSE, KERNEL,
                                    iterations=2)
        # Closing can bridge a token to tape beside it; open again to cut
        # such thin bridges.
        in_range = cv2.morphologyEx(in_range, cv2.MORPH_OPEN, KERNEL)
        contours, _ = cv2.findContours(in_range, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            if area < MIN_AREA or perimeter == 0:
                continue
            (x, y), radius = cv2.minEnclosingCircle(contour)
            if not MIN_RADIUS <= radius <= MAX_RADIUS:
                continue
            if 4 * np.pi * area / perimeter ** 2 < MIN_CIRCULARITY:
                continue
            if area / (np.pi * radius ** 2) < MIN_FILL:
                continue
            found.append((area, color, x + x0, y + y0, radius))

    # A blob can match two overlapping ranges, or one range twice; keep
    # only the largest match at each spot.
    tokens = []
    for _, color, x, y, radius in sorted(found, reverse=True):
        if all(np.hypot(x - tx, y - ty) > max(radius, tr)
               for _, tx, ty, tr in tokens):
            tokens.append((color, x, y, radius))
    return tokens


class TokenZones:
    """Locks the arena, then counts the tokens in each base and zone."""

    def __init__(self):
        self.detect_tags = make_detector()
        self.homography = None  # Camera pixels to arena centimetres
        self.inverse = None
        # Neutral zone to its outline in arena centimetres. A zone keeps
        # its outline when the arena locks again with its tag covered.
        self.neutral = {}
        self.missing = list(BASE_IDS)
        self.stray = []  # Base tag IDs only seen on a tag too small for one
        self.skewed = False  # Whether the base tags make no square arena
        self.corner_ids = []  # The corner tags the arena was squared up by
        self.corners_since = None  # When both base tags came into view
        self.confirmed = defaultdict(int)  # (zone, color) to a count
        self.pending = {}  # (zone, color) to (count, seen since)
        self.events = deque(maxlen=MAX_EVENTS)
        self.started = time.time()
        # Called as listener(zone, color, old_count, new_count).
        self.listeners = []
        self.keys_hint = 'space re-lock   s save   q quit'
        # Base to the team label drawn beside it, such as {'Blue': 'T6'}.
        self.names = None

    def to_arena(self, points):
        return cv2.perspectiveTransform(
            np.float32(points).reshape(-1, 1, 2), self.homography
        ).reshape(-1, 2)

    def to_camera(self, points):
        return cv2.perspectiveTransform(
            np.float32(points).reshape(-1, 1, 2), self.inverse
        ).reshape(-1, 2)

    def unlock(self):
        self.homography = None
        self.corners_since = None

    def missing_zones(self):
        """Neutral zones whose tags have not been seen yet."""
        return [zone for zone in NEUTRAL_ZONES if zone not in self.neutral]

    def lock(self, frame):
        """Lock the arena once both base tags have stayed in view.

        Waiting a moment keeps it from locking onto a base tag that is
        still being put down.
        """
        corners, ids = self.detect_tags(
            cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        tags = []
        if ids is not None:
            tags = [(int(i), c[0]) for c, i in zip(corners, ids.flatten())]
        base_tags = largest_tags(tags, BASE_IDS)
        self.missing = [i for i in BASE_IDS if i not in base_tags]
        self.stray = [] if self.missing else stray_corners(base_tags)
        outline = None
        if not self.missing and not self.stray:
            outline = arena_outline(*(base_tags[i] for i in BASE_IDS))
            outline, self.corner_ids = fix_corners(outline, tags,
                                                   CORNER_SCALES)
        self.skewed = outline is not None and not square_enough(outline)
        if outline is None or self.skewed:
            self.corners_since = None
            return
        if self.corners_since is None:
            self.corners_since = time.time()
        if time.time() - self.corners_since < LOCK_S:
            return

        length = ARENA_CM
        self.homography = cv2.getPerspectiveTransform(outline, ARENA_POINTS)
        self.inverse = np.linalg.inv(self.homography)
        self.find_neutral_zones(tags)

        # Only look for tokens on the arena, to skip things around it.
        edge = EDGE_CM
        outline = self.to_camera([[-edge, -edge], [length + edge, -edge],
                                  [length + edge, length + edge],
                                  [-edge, length + edge]])
        x, y, w, h = cv2.boundingRect(np.int32(outline))
        x0, y0 = max(x, 0), max(y, 0)
        x1 = min(x + w, frame.shape[1])
        y1 = min(y + h, frame.shape[0])
        self.roi = (x0, y0, x1, y1)
        self.mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.fillPoly(self.mask, [np.int32(outline - (x0, y0))], 255)

        if len(self.corner_ids) == 2:
            corners = 'all four corners from tags'
        else:
            guessed = 2 - len(self.corner_ids)
            corners = (f'{guessed} corner(s) without a corner tag, '
                       'so a few cm out')
        missing = self.missing_zones()
        if missing:
            unseen = ', '.join(f'{zone} (tag {NEUTRAL_TAGS[zone]})'
                               for zone in missing)
            self.log(f'Arena locked ({corners}), but no tag seen for '
                     f'{unseen}: uncover it and lock again')
        else:
            self.log(f'Arena locked ({corners}), with all three neutral '
                     'zones')

    def find_neutral_zones(self, tags):
        """Take each neutral zone from its tag, if the tag is on the arena.

        If a zone's tag is on the arena twice, the larger copy is taken.
        """
        sizes = {}
        for tag_id, points in tags:
            zone = ZONE_OF_TAG.get(tag_id)
            if zone is None:
                continue
            square = self.to_arena(points)
            center = square.mean(axis=0)
            size = cv2.contourArea(square)
            on_arena = all(0 <= v <= ARENA_CM for v in center)
            if not on_arena or size <= sizes.get(zone, 0):
                continue
            sizes[zone] = size
            self.neutral[zone] = np.float32(
                center + ZONE_SCALE * (square - center))

    def zone_of(self, point):
        """Return the zone a point in centimetres is in, or None."""
        for side, corner in BASE_CORNERS.items():
            if np.hypot(*(point - corner)) <= BASE_RADIUS_CM:
                return side
        for zone, outline in self.neutral.items():
            inside = cv2.pointPolygonTest(
                outline, (float(point[0]), float(point[1])), False)
            if inside >= 0:
                return zone
        return None

    def update(self, frame, now):
        """Find the tokens in one frame, and update the zone counts."""
        placed = []
        seen = defaultdict(int)
        for color, x, y, radius in find_tokens(frame, self.mask, self.roi):
            zone = self.zone_of(self.to_arena([(x, y)])[0])
            placed.append((color, x, y, radius))
            if zone is not None:
                seen[(zone, color)] += 1
        for key in set(self.confirmed) | set(seen):
            self.settle(key, seen.get(key, 0), now)
        return placed

    def settle(self, key, count, now):
        """Take a zone's new count once it has held long enough."""
        current = self.confirmed[key]
        if count == current:
            self.pending.pop(key, None)
            return
        pending, since = self.pending.get(key, (None, now))
        if pending != count:
            self.pending[key] = (count, now)
            return
        if now - since < (ARRIVE_S if count > current else LEAVE_S):
            return
        self.confirmed[key] = count
        del self.pending[key]

        zone, color = key
        self.log(f'{zone_name(zone)}: {count - current:+d} {color}, '
                 f'now {count}')
        for listener in self.listeners:
            listener(zone, color, current, count)

    def log(self, text):
        elapsed = int(time.time() - self.started)
        line = f'{elapsed // 60:02d}:{elapsed % 60:02d}  {text}'
        self.events.appendleft(line)
        print(line, flush=True)

    def counts(self):
        """Return {zone: {color: count}} for each base and neutral zone."""
        return {zone: {color: self.confirmed.get((zone, color), 0)
                       for color in COLORS}
                for zone in ZONES}

    def draw(self, frame, placed, fps):
        """Return the camera view beside the token counts in each zone."""
        return cv2.hconcat([self.draw_view(frame, placed, fps),
                            self.draw_panel()])

    def draw_view(self, frame, placed, fps):
        """Return the camera view with the zones and tokens drawn on."""
        s = VIEW_HEIGHT / frame.shape[0]
        view = cv2.resize(frame, None, fx=s, fy=s,
                          interpolation=cv2.INTER_AREA)

        names = self.names or {}
        if self.homography is not None:
            # The arena found from the base tags: its other two corners
            # should land on the board's corners.
            cv2.polylines(view, [np.int32(self.to_camera(ARENA_POINTS) * s)],
                          True, GRAY, 1)
            for side, (cx, cy) in BASE_CORNERS.items():
                # Unit steps from this corner into the arena.
                sx = 1 if cx == 0 else -1
                sy = 1 if cy == 0 else -1
                arc = [(cx + sx * BASE_RADIUS_CM * np.cos(a),
                        cy + sy * BASE_RADIUS_CM * np.sin(a))
                       for a in np.linspace(0, np.pi / 2, 20)]
                outline = self.to_camera([(cx, cy)] + arc) * s
                cv2.polylines(view, [np.int32(outline)], True,
                              SIDE_BGR[side], 2)
                # Label the base just outside its corner, kept in the view.
                text = f'{side} base'
                if side in names:
                    text += f' {names[side]}'
                width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX,
                                        0.6, 2)[0][0]
                x, y = self.to_camera([(cx - sx * 6, cy - sy * 6)])[0] * s
                x = min(max(x - 35, 5), view.shape[1] - width - 5)
                y = min(max(y + 5, 20), VIEW_HEIGHT - 10)
                label(view, text, (x, y), SIDE_BGR[side])
            for zone, outline in self.neutral.items():
                outline = self.to_camera(outline) * s
                cv2.polylines(view, [np.int32(outline)], True, CYAN, 2)
                label(view, zone, (outline[:, 0].mean() - 15,
                                   outline[:, 1].min() - 8), CYAN)

        for color, x, y, radius in placed:
            center = (int(x * s), int(y * s))
            ring = int(radius * s) + 5
            cv2.circle(view, center, ring, (0, 0, 0), 4)
            cv2.circle(view, center, ring, TOKEN_BGR[color], 2)

        if self.homography is None and self.missing:
            status = [(f'Looking for base tags, missing {self.missing}',
                       RED)]
        elif self.homography is None and self.stray:
            ids = ', '.join(str(i) for i in self.stray)
            status = [(f'Tag {ids} too small for a base tag: spare copy in '
                       'view?', RED)]
        elif self.homography is None and self.skewed:
            status = [('Base tags make no square arena: are they in '
                       'opposite corners?', RED)]
        elif self.homography is None:
            status = [('Both base tags found, locking', CYAN)]
        else:
            status = [(f'Arena locked   {len(placed)} tokens', CYAN)]
            missing = self.missing_zones()
            if missing:
                unseen = ', '.join(f'{zone} (tag {NEUTRAL_TAGS[zone]})'
                                   for zone in missing)
                status.append((f'No tag seen for {unseen}: uncover it, '
                               're-lock', RED))
        lines = [(f'{fps:4.1f} fps', WHITE)] + status
        lines.append((self.keys_hint, WHITE))
        top = VIEW_HEIGHT - 20 - 28 * (len(lines) - 1)
        for row, (text, color) in enumerate(lines):
            label(view, text, (10, top + 28 * row), color, 0.7)
        return view

    def draw_panel(self):
        panel = np.full((VIEW_HEIGHT, PANEL_WIDTH, 3), 30, np.uint8)
        label(panel, 'Tokens in zones', (20, 40), WHITE, 0.9)
        y = 95
        for zone in ZONES:
            label(panel, zone_name(zone), (20, y), WHITE, 0.75)
            for column, color in enumerate(COLORS):
                count = self.confirmed.get((zone, color), 0)
                label(panel, f'{color[0]} {count}', (190 + 62 * column, y),
                      TOKEN_BGR[color] if count else GRAY, 0.75)
            y += 45
        label(panel, 'Changes', (20, y + 10), WHITE, 0.75)
        for row, line in enumerate(self.events):
            label(panel, line, (20, y + 45 + 26 * row), WHITE, 0.55)
        return panel


def main():
    parser = argparse.ArgumentParser(
        description='Track the tokens in the arena bases and neutral zones.')
    parser.add_argument('--device', type=int, default=0,
                        help='camera index (default 0, /dev/video0)')
    args = parser.parse_args()

    camera = open_camera(args.device, 1600, 1200)
    zones = TokenZones()
    window = 'Token zones'
    cv2.namedWindow(window)
    fps = 0.0
    last = time.time()
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                print('Lost the camera')
                break
            now = time.time()
            fps = 0.9 * fps + 0.1 / max(now - last, 1e-3)
            last = now

            placed = []
            if zones.homography is None:
                zones.lock(frame)
            else:
                placed = zones.update(frame, now)
            shown = zones.draw(frame, placed, fps)
            cv2.imshow(window, shown)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord(' '):
                zones.unlock()
            elif key == ord('s'):
                path = os.path.abspath(
                    time.strftime('token_zones_%Y%m%d_%H%M%S.jpg'))
                cv2.imwrite(path, shown)
                print('Saved', path)
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
