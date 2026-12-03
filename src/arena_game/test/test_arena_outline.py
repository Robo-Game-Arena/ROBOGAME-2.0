"""Tests for finding the arena from the two base tags alone."""
import cv2
import numpy as np

from arena_game.arena_check import (
    arena_outline, fix_corners, make_detector, square_enough, stray_corners)
from arena_game.token_zones import (
    ARENA_CM, ARENA_POINTS, BASE_TAGS, CORNER_SCALES, LOCK_S, NEUTRAL_TAGS,
    TokenZones, ZONE_SCALE)

TAG_CM = 14.0  # Black square of a base tag
# Where the arena's corners were in the camera view in October 2026,
# clockwise from the top left: turned about 10 degrees, with some
# perspective.
CAMERA = np.float32([[532, 117], [1293, 250], [1123, 983], [429, 842]])


def tag(x, y, side=TAG_CM):
    """A tag's black square in arena cm, corners clockwise from (x, y)."""
    return np.float32([[x, y], [x + side, y], [x + side, y + side],
                       [x, y + side]])


def seen(points, homography, quarter_turns):
    """The tag's corners as the detector gives them, clockwise in view
    from the tag's first corner, for a tag turned some quarter turns."""
    camera = cv2.perspectiveTransform(points.reshape(-1, 1, 2), homography)
    return np.roll(camera.reshape(-1, 2), -quarter_turns, axis=0)


def test_outline_whichever_way_the_tags_are_turned():
    far = ARENA_CM - TAG_CM
    for start in range(4):  # Which corner of the view Blue's base is in
        view = np.roll(CAMERA, -start, axis=0)
        homography = cv2.getPerspectiveTransform(ARENA_POINTS, view)
        for blue_turns in range(4):
            for red_turns in range(4):
                blue = seen(tag(0, 0), homography, blue_turns)
                red = seen(tag(far, far), homography, red_turns)
                outline = arena_outline(blue, red)
                # In order around the arena, starting at Blue's corner.
                assert np.abs(outline - view).max() < 0.05
                assert square_enough(outline)


def test_tags_in_neighbouring_corners_make_no_arena():
    homography = cv2.getPerspectiveTransform(ARENA_POINTS, CAMERA)
    far = ARENA_CM - TAG_CM
    for blue_turns in range(4):
        for red_turns in range(4):
            blue = seen(tag(0, 0), homography, blue_turns)
            red = seen(tag(far, 0), homography, red_turns)
            assert not square_enough(arena_outline(blue, red))


def turned_tag(x, y, degrees):
    """A base tag's black square in arena cm, turned about its corner at
    (x, y), as the lens bends a tag's edges near the corners of the view."""
    square = tag(x, y) - (x, y)
    angle = np.radians(degrees)
    turn = np.float32([[np.cos(angle), -np.sin(angle)],
                       [np.sin(angle), np.cos(angle)]])
    return np.float32(square @ turn.T + (x, y))


def test_corner_tags_fix_the_corners_between_the_bases():
    homography = cv2.getPerspectiveTransform(ARENA_POINTS, CAMERA)
    far = ARENA_CM - TAG_CM
    # Base tags whose edges are off by 2 degrees put the worked out
    # corners centimetres out.
    blue = seen(turned_tag(0, 0, 2), homography, 1)
    red = seen(tag(far, far), homography, 3)
    worked_out = arena_outline(blue, red)
    assert np.abs(worked_out - CAMERA).max() > 10

    # Tag 5 cut close in the (L, 0) corner; zone plate 3 in the (0, L)
    # corner, its black square a cell in from the walls.
    cell = TAG_CM / 7
    corner_5 = seen(tag(far, 0), homography, 2)
    plate_3 = seen(tag(cell, far - cell), homography, 1)
    scales = {5: 1.0, 3: ZONE_SCALE}
    outline, used = fix_corners(worked_out, [(5, corner_5), (3, plate_3)],
                                scales)
    assert used == [5, 3]
    assert np.abs(outline[[1, 3]] - CAMERA[[1, 3]]).max() < 0.5
    assert square_enough(outline)


def test_corner_tags_away_from_the_corners_count_for_nothing():
    homography = cv2.getPerspectiveTransform(ARENA_POINTS, CAMERA)
    far = ARENA_CM - TAG_CM
    blue = seen(tag(0, 0), homography, 0)
    red = seen(tag(far, far), homography, 0)
    outline = arena_outline(blue, red)
    # A plate 20 cm along the side from a corner, and one mid-arena.
    plate_3 = seen(tag(far - 20, 0), homography, 0)
    corner_5 = seen(tag(50, 50), homography, 0)
    fixed, used = fix_corners(outline, [(3, plate_3), (5, corner_5)],
                              CORNER_SCALES)
    assert used == []
    assert np.array_equal(fixed, outline)


def test_a_much_smaller_copy_is_no_base_tag():
    assert stray_corners({4: tag(0, 0), 0: tag(50, 50, side=6)}) == [0]
    assert stray_corners({4: tag(0, 0), 0: tag(98, 98)}) == []


PPC = 10  # Drawing pixels per cm
MARGIN_CM = 20  # White board drawn around the arena
NEUTRAL_CENTERS = {'N1': (38, 40), 'N2': (60, 78), 'N3': (86, 40)}


def marker(tag_id, side):
    """A tag25h9 tag's black square, side pixels across."""
    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_APRILTAG_25h9)
    if hasattr(cv2.aruco, 'generateImageMarker'):  # OpenCV 4.7 and newer
        return cv2.aruco.generateImageMarker(dictionary, tag_id, side)
    return cv2.aruco.drawMarker(dictionary, tag_id, side)


def put_tag(board, tag_id, x, y, quarter_turns):
    """Print a tag25h9 tag on the board, its black square TAG_CM across
    with its top left at (x, y) cm, on white one cell wider all round."""
    side = int(TAG_CM * PPC)
    image = np.rot90(marker(tag_id, side), quarter_turns)
    x0, y0 = (int(round((v + MARGIN_CM) * PPC)) for v in (x, y))
    cell = side // 7
    board[y0 - cell:y0 + side + cell, x0 - cell:x0 + side + cell] = 255
    board[y0:y0 + side, x0:x0 + side] = image[..., None]


def camera_view(blue_turns, red_turns):
    """The arena with its two base tags and three zone plates, as the
    camera saw it in October, at 1600x1200."""
    size = int((ARENA_CM + 2 * MARGIN_CM) * PPC)
    board = np.full((size, size, 3), 235, np.uint8)
    far = ARENA_CM - TAG_CM
    put_tag(board, BASE_TAGS['Blue'], 0, 0, blue_turns)
    put_tag(board, BASE_TAGS['Red'], far, far, red_turns)
    for turns, (zone, (x, y)) in enumerate(NEUTRAL_CENTERS.items()):
        put_tag(board, NEUTRAL_TAGS[zone], x - TAG_CM / 2, y - TAG_CM / 2,
                turns)
    to_camera = cv2.getPerspectiveTransform(
        (ARENA_POINTS + MARGIN_CM) * PPC, CAMERA)
    return cv2.warpPerspective(board, to_camera, (1600, 1200),
                               flags=cv2.INTER_AREA,
                               borderValue=(90, 90, 90))


def test_locks_from_the_base_tags_in_view():
    for blue_turns, red_turns in ((0, 0), (1, 2), (3, 1)):
        frame = camera_view(blue_turns, red_turns)
        zones = TokenZones()
        zones.log = lambda text: None
        zones.lock(frame)
        assert zones.missing == [] and zones.stray == []
        assert not zones.skewed
        zones.corners_since -= LOCK_S + 1  # As if seen a while already
        zones.lock(frame)
        assert zones.homography is not None
        assert zones.corner_ids == []  # No zone plate is in a corner
        # The arena's far corners land within 3 px, about half a cm.
        assert np.abs(zones.to_camera(ARENA_POINTS) - CAMERA).max() < 3

        assert sorted(zones.neutral) == ['N1', 'N2', 'N3']
        for zone, center in NEUTRAL_CENTERS.items():
            outline = zones.neutral[zone]
            assert np.abs(outline.mean(axis=0) - center).max() < 1
            side = np.linalg.norm(outline[1] - outline[0])
            assert abs(side - ZONE_SCALE * TAG_CM) < 1


def test_finds_a_base_tag_with_a_thin_white_rim_on_the_black_base():
    # On the field, the base tags had only 3 to 5 mm of white around the
    # black square and lay on the black base, and the camera saw their
    # black as dark gray. Finding tags by their outline missed them.
    side = int(TAG_CM * PPC)
    rim = int(0.2 * side / 7)  # A fifth of a cell, 4 mm
    base, black = 40, 90
    image = np.full((600, 600), base, np.uint8)
    tag = np.where(marker(4, side) > 127, 255, black).astype(np.uint8)
    image[150 - rim:150 + side + rim, 150 - rim:150 + side + rim] = 255
    image[150:150 + side, 150:150 + side] = tag
    # As the camera sees it: about 7 px a cm, turned, a little blurred.
    turn = cv2.getRotationMatrix2D((300, 300), 8, 7.3 / PPC)
    image = cv2.warpAffine(image, turn, (600, 600), flags=cv2.INTER_AREA,
                           borderValue=base)
    image = cv2.GaussianBlur(image, (0, 0), 1.0)
    _, ids = make_detector()(image)
    assert ids is not None and 4 in ids.flatten()
