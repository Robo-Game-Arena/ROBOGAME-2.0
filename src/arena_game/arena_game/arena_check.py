#!/usr/bin/env python3
"""Live check of the arena camera, its AprilTags and the arena calibration.

The left half of the window shows the camera with every tag25h9 AprilTag
outlined and labelled with its ID, and the arena outline found from the two
base tags. Those tags lie in opposite corners. The arena's other two corners
come from the corner tags lying in them, or where there is none, from where
the sides running from the base tags meet, which the camera's wide-angle
lens can put a few centimetres out. The right half warps the arena to a
top-down view with a 10 cm grid, with the Blue base tag's corner at (0, 0)
and the Red one's at (L, L). If the calibration holds, the grid sits square
on the board, the outline's corners land on the board's corners, and every
other tag reads its position in centimetres.

    ros2 run arena_game arena_check

Keys: space locks the arena outline and then shows how far it has moved
since, s saves a snapshot, q quits.

It needs no ROS, and runs on OpenCV 4.6 (the NUC) as well as 4.7 and newer.
"""
import argparse
from collections import Counter
import os
import sys
import time

import cv2
import numpy as np

VIEW_HEIGHT = 800  # Height of each half of the window, in screen pixels
MARGIN_CM = 5  # Floor shown around the arena in the top-down view
GRID_CM = 10
DRIFT_WARNING_PX = 3  # Corner movement that means the camera or arena moved

WHITE = (255, 255, 255)
GREEN = (0, 220, 0)
YELLOW = (0, 220, 255)
BLUE = (255, 160, 0)
RED = (0, 0, 255)


def make_detector():
    """Return a function that finds tag25h9 tags in a grayscale image.

    It looks for tags in two ways, and returns (corners, ids) like
    cv2.aruco.detectMarkers. The AprilTag way finds a tag by its edges, and
    reads tags with only a thin white rim, such as the base tags lying on
    the black bases; the default way, which finds a tag by its outline,
    loses those. The default way still reads a tag with a corner hidden,
    such as a zone plate under an obstacle, which the AprilTag way gives up
    on. A tag ID the AprilTag way found is taken from it alone, as its
    corners are the more exact. On the NUC the two take about 65 and 10 ms
    a frame; the arena is only looked for until it locks.
    """
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_25h9)
    finders = []
    for method in (cv2.aruco.CORNER_REFINE_APRILTAG,
                   cv2.aruco.CORNER_REFINE_SUBPIX):
        if hasattr(cv2.aruco, 'ArucoDetector'):  # OpenCV 4.7 and newer
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = method
            detector = cv2.aruco.ArucoDetector(dictionary, params)
            finders.append(detector.detectMarkers)
        else:
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = method
            finders.append(
                lambda gray, params=params: cv2.aruco.detectMarkers(
                    gray, dictionary, parameters=params))

    def detect(gray):
        corners, ids = [], []
        for finder in finders:
            found, found_ids = finder(gray)[:2]
            if found_ids is None:
                continue
            known = set(ids)
            for points, tag_id in zip(found, found_ids.flatten()):
                if int(tag_id) not in known:
                    corners.append(points)
                    ids.append(int(tag_id))
        if not ids:
            return corners, None
        return corners, np.array(ids, np.int32).reshape(-1, 1)

    return detect


def open_camera(device, width, height):
    """Open the arena camera at full frame rate."""
    backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_ANY
    camera = cv2.VideoCapture(device, backend)
    # Uncompressed video manages only 5 fps at 1600x1200, so ask for MJPG,
    # and ask for it before the size.
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    camera.set(cv2.CAP_PROP_FPS, 30)
    if not camera.isOpened():
        sys.exit(f'Could not open camera {device}. '
                 'Close any other program using it, then try again.')
    return camera


def largest_tags(tags, wanted_ids):
    """Return the four points of the largest tag seen for each wanted ID.

    The base tags are printed larger than any spare copy, so if a base
    tag's ID also turns up on a smaller tag, the base tag is still the one
    taken.
    """
    found = {}
    for tag_id, points in tags:
        if tag_id not in wanted_ids:
            continue
        if tag_id not in found or (
                cv2.contourArea(points) > cv2.contourArea(found[tag_id])):
            found[tag_id] = points
    return found


def stray_corners(base_tags, ratio=0.65):
    """Return the IDs of base tags that look too small to be base tags.

    The base tags are printed the same size, and perspective changes their
    size in the image by about a quarter at most. One much smaller than the
    other is a spare copy of that ID elsewhere in view, such as on the desk,
    taken while the real base tag was hidden.
    """
    areas = {i: cv2.contourArea(p) for i, p in base_tags.items()}
    return [i for i, area in areas.items()
            if area < ratio * np.median(
                [other for j, other in areas.items() if j != i])]


def intersect(p1, p2, q1, q2):
    """Return where the line through p1 and p2 meets the one through q1, q2."""
    line_p = np.cross([p1[0], p1[1], 1.0], [p2[0], p2[1], 1.0])
    line_q = np.cross([q1[0], q1[1], 1.0], [q2[0], q2[1], 1.0])
    x, y, w = np.cross(line_p, line_q)
    if abs(w) < 1e-9:  # Parallel lines never meet
        return np.float32([np.inf, np.inf])
    return np.float32([x / w, y / w])


def arena_outline(first, second):
    """Return the arena's corners in camera pixels, from the tags in two
    opposite corners, each given as the four points the detector found.

    Each tag lies square in its corner, turned any way round. Its point
    farthest from the other tag is the arena's corner, and its edges from
    there run along two sides of the arena. The arena's other two corners
    are where the sides from the two tags meet. The corners come in order
    around the arena, starting at the first tag's corner.
    """
    def corner(points, other):
        far = int(np.argmax(
            np.linalg.norm(points - other.mean(axis=0), axis=1)))
        return points[far], points[(far + 1) % 4], points[(far + 3) % 4]

    a, a_next, a_prev = corner(first, second)
    c, c_next, c_prev = corner(second, first)
    return np.float32([a, intersect(a, a_next, c, c_prev),
                       c, intersect(a, a_prev, c, c_next)])


def fix_corners(outline, tags, scales):
    """Move the arena's two corners between the base tags onto the corner
    tags lying in them, where there are any.

    Those two corners, worked out from the base tags alone, run off along
    the arena's sides, and a wide-angle lens bends the sides in view.
    outline comes from arena_outline, tags are (ID, points) for every tag
    in view, and scales gives each corner tag ID how far its square reaches
    into its corner, as a multiple of its black square. A corner tag counts
    for a corner if its reach lands within about a tenth of the arena's
    side of where the corner was worked out to be. Returns the new outline
    and the IDs of the corner tags used.
    """
    outline = np.float32(outline).copy()
    middle = outline.mean(axis=0)
    side = np.linalg.norm(outline - np.roll(outline, 1, axis=0),
                          axis=1).mean()
    used = []
    for index in (1, 3):
        best = None
        for tag_id, points in tags:
            if tag_id not in scales:
                continue
            center = points.mean(axis=0)
            far = points[int(np.argmax(
                np.linalg.norm(points - middle, axis=1)))]
            reach = center + scales[tag_id] * (far - center)
            miss = np.linalg.norm(reach - outline[index])
            if miss < 0.12 * side and (best is None or miss < best[0]):
                best = (miss, reach, tag_id)
        if best is not None:
            outline[index] = best[1]
            used.append(best[2])
    return outline, used


def square_enough(outline):
    """Whether four corners could be the arena seen from above: a convex
    shape with no side under half or over twice the average. Base tags in
    neighbouring corners, rather than opposite ones, fail this.
    """
    if not np.all(np.isfinite(outline)):
        return False
    sides = np.linalg.norm(outline - np.roll(outline, 1, axis=0), axis=1)
    return bool(cv2.isContourConvex(np.float32(outline).reshape(-1, 1, 2))
                and sides.min() > 0.5 * sides.mean()
                and sides.max() < 2 * sides.mean())


def label(image, text, origin, color=WHITE, scale=0.6):
    """Draw text with a dark outline, so it reads on the white board."""
    origin = (int(origin[0]), int(origin[1]))
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, scale,
                color, 2, cv2.LINE_AA)


class ArenaCheck:
    """Draws the camera and top-down views, and holds the arena lock."""

    def __init__(self, base_ids, arena_cm, corner_scales=None):
        self.base_ids = base_ids  # Opposite corners, the first at (0, 0)
        self.arena_cm = arena_cm
        # Corner tag ID to how far it reaches into its corner (fix_corners).
        self.corner_scales = corner_scales or {}
        self.corner_ids = []  # The corner tags the outline was taken from
        self.detect = make_detector()
        self.homography = None  # Camera pixels to arena centimetres
        self.seen = {}  # Base tag ID to that tag's four points
        self.outline = None  # The arena's corners in view, in pixels
        self.locked = None  # The outline when the arena was locked

        # Arena centimetres to top-down view pixels, leaving a margin.
        self.scale = VIEW_HEIGHT / (arena_cm + 2 * MARGIN_CM)
        offset = self.scale * MARGIN_CM
        self.to_view = np.array([[self.scale, 0, offset],
                                 [0, self.scale, offset],
                                 [0, 0, 1]])

    def find_outline(self, tags):
        """Return the arena's corners from the base tags in view, or None.

        None when a base tag is missing, looks like a spare copy, or the
        two do not make a square arena.
        """
        self.seen = largest_tags(tags, self.base_ids)
        self.corner_ids = []
        if len(self.seen) < len(self.base_ids) or stray_corners(self.seen):
            return None
        outline = arena_outline(*(self.seen[i] for i in self.base_ids))
        outline, self.corner_ids = fix_corners(outline, tags,
                                               self.corner_scales)
        return outline if square_enough(outline) else None

    def is_base(self, tag_id, points):
        return self.seen.get(tag_id) is points

    def to_arena(self, points):
        """Map camera pixels to arena centimetres."""
        return cv2.perspectiveTransform(
            points.reshape(-1, 1, 2).astype(np.float32),
            self.homography).reshape(-1, 2)

    def view_point(self, arena_point):
        """Map arena centimetres to a pixel in the top-down view."""
        x, y = (np.asarray(arena_point) + MARGIN_CM) * self.scale
        return int(round(x)), int(round(y))

    def toggle_lock(self):
        """Lock the outline to the arena in view, or unlock it."""
        if self.locked is not None:
            self.locked = None
            return 'Arena unlocked'
        if self.outline is None:
            return 'Cannot lock: the two base tags must be in view'
        self.locked = self.outline.copy()
        corners = ', '.join(f'({x:.0f}, {y:.0f})' for x, y in self.locked)
        return f'Arena locked with corners at {corners} px'

    def process(self, frame, fps=0.0):
        """Detect the tags in one frame and return the window image."""
        corners, ids = self.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        tags = []
        if ids is not None:
            tags = [(int(i), c[0]) for c, i in zip(corners, ids.flatten())]
        self.outline = self.find_outline(tags)

        if self.locked is None and self.outline is not None:
            length = self.arena_cm
            arena_corners = np.float32(
                [[0, 0], [length, 0], [length, length], [0, length]])
            self.homography = cv2.getPerspectiveTransform(
                self.outline, arena_corners)

        return cv2.hconcat([
            self.draw_camera(frame, tags, fps),
            self.draw_top_down(frame, tags),
        ])

    def draw_camera(self, frame, tags, fps):
        s = VIEW_HEIGHT / frame.shape[0]
        view = cv2.resize(frame, None, fx=s, fy=s,
                          interpolation=cv2.INTER_AREA)
        counts = Counter(tag_id for tag_id, _ in tags)

        for tag_id, points in tags:
            text = str(tag_id)
            if self.is_base(tag_id, points) or tag_id in self.corner_ids:
                color = BLUE
            else:
                color = RED if counts[tag_id] > 1 else GREEN
            if self.homography is not None:
                x, y = self.to_arena(points).mean(axis=0)
                text += f' ({x:.0f}, {y:.0f})'
            cv2.polylines(view, [np.int32(points * s)], True, color, 2)
            label(view, text, (points[:, 0].max() * s + 6,
                               points[:, 1].mean() * s + 6), YELLOW)

        if self.locked is not None:
            cv2.polylines(view, [np.int32(self.locked * s)], True, BLUE, 3)
        elif self.outline is not None:
            cv2.polylines(view, [np.int32(self.outline * s)], True, YELLOW,
                          2)

        lines = [(f'{fps:4.1f} fps   {len(tags)} tags', WHITE)]
        missing = [i for i in self.base_ids if i not in self.seen]
        if missing:
            lines.append((f'Base tags not seen: {missing}', RED))
        elif self.outline is None:
            lines.append(('Base tags make no square arena: not in opposite '
                          'corners, or a spare copy in view?', RED))
        elif len(self.corner_ids) < 2:
            guessed = 2 - len(self.corner_ids)
            lines.append((f'{guessed} corner(s) without a corner tag: may be '
                          'a few cm out', YELLOW))
        if self.locked is not None and self.outline is not None:
            drift = float(np.linalg.norm(self.outline - self.locked,
                                         axis=1).max())
            color = RED if drift > DRIFT_WARNING_PX else BLUE
            lines.append((f'LOCKED, corners moved {drift:.1f} px', color))
        elif self.locked is not None:
            lines.append(('LOCKED, base tags out of view', RED))
        duplicates = sorted(i for i, n in counts.items() if n > 1)
        if duplicates:
            lines.append((f'Tag IDs seen twice: {duplicates}', RED))
        lines.append(('space lock   s save   q quit', WHITE))
        for row, (text, color) in enumerate(lines):
            label(view, text, (10, 30 + 28 * row), color, 0.7)
        return view

    def draw_top_down(self, frame, tags):
        if self.homography is None:
            view = np.zeros((VIEW_HEIGHT, VIEW_HEIGHT, 3), np.uint8)
            label(view, 'Waiting to see both base tags', (20, 40), YELLOW)
            return view

        view = cv2.warpPerspective(frame, self.to_view @ self.homography,
                                   (VIEW_HEIGHT, VIEW_HEIGHT))
        length = self.arena_cm
        for cm in range(0, int(length) + 1, GRID_CM):
            cv2.line(view, self.view_point((cm, 0)),
                     self.view_point((cm, length)), GREEN, 1)
            cv2.line(view, self.view_point((0, cm)),
                     self.view_point((length, cm)), GREEN, 1)
            x, y = self.view_point((cm, 0))
            label(view, str(cm), (x - 8, y - 8), GREEN, 0.4)
            x, y = self.view_point((0, cm))
            label(view, str(cm), (x - 30, y + 4), GREEN, 0.4)
        cv2.rectangle(view, self.view_point((0, 0)),
                      self.view_point((length, length)), BLUE, 2)
        label(view, f'cm, tag {self.base_ids[0]} at (0, 0)',
              (8, VIEW_HEIGHT - 10), WHITE, 0.45)

        for tag_id, points in tags:
            if self.is_base(tag_id, points):
                continue
            arena = self.to_arena(points)
            center = arena.mean(axis=0)
            # An arrow through the middle of the tag's top edge shows
            # which way the tag, and later a robot, is facing.
            front = (arena[0] + arena[1]) / 2
            cv2.arrowedLine(view, self.view_point(center),
                            self.view_point(center + 3 * (front - center)),
                            RED, 2, tipLength=0.3)
            x, y = self.view_point(center)
            label(view, f'{tag_id} ({center[0]:.0f}, {center[1]:.0f})',
                  (x + 14, y - 14), YELLOW)
        return view


def main():
    # token_zones.py imports this file, so its arena layout, the one place
    # the tag IDs are set, is imported here rather than at the top.
    from arena_game.token_zones import ARENA_CM, BASE_TAGS, CORNER_SCALES

    parser = argparse.ArgumentParser(
        description='Live check of the arena camera and its calibration.')
    parser.add_argument('--device', type=int, default=0,
                        help='camera index (default 0, /dev/video0)')
    parser.add_argument('--width', type=int, default=1600)
    parser.add_argument('--height', type=int, default=1200)
    parser.add_argument('--arena-cm', type=float, default=ARENA_CM,
                        help='length of each side of the arena, between the '
                             f'corners the base tags sit in (default '
                             f'{ARENA_CM:g})')
    parser.add_argument('--bases',
                        default=f'{BASE_TAGS["Blue"]},{BASE_TAGS["Red"]}',
                        help='Blue and Red base tag IDs, in opposite corners '
                             '(default from token_zones.py)')
    args = parser.parse_args()

    check = ArenaCheck([int(i) for i in args.bases.split(',')],
                       args.arena_cm, CORNER_SCALES)
    camera = open_camera(args.device, args.width, args.height)
    print('Camera opened at {}x{}'.format(
        int(camera.get(cv2.CAP_PROP_FRAME_WIDTH)),
        int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))))
    print('Keys: space locks or unlocks the arena, s saves a snapshot, '
          'q quits')

    window = 'Arena check'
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

            shown = check.process(frame, fps)
            cv2.imshow(window, shown)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord(' '):
                print(check.toggle_lock())
            elif key == ord('s'):
                path = os.path.abspath(
                    time.strftime('arena_check_%Y%m%d_%H%M%S.jpg'))
                cv2.imwrite(path, shown)
                print('Saved', path)
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
