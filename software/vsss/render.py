"""
Drawing of the robots' top markers

Each robot wears an "ArUco Original" marker: 70 mm of marker plus a 5 mm white
margin (80 x 80 mm in total). The blue team uses IDs 256, 272, 273 (white on
blue) and the yellow team 955, 771, 939 (yellow on black).

"""

import pygame

# Index = robot id in the simulator (0, 1, 2)
ARUCO_IDS = {"blue": [256, 272, 273], "yellow": [955, 771, 939]}

# (dark cells, light cells) for each team. The margin is always white.
ARUCO_COLORS = {"blue": ((0, 0, 255), (255, 255, 255)),
                "yellow": ((0, 0, 0), (255, 255, 0))}
MARGIN_COLOR = (255, 255, 255)
FRONT_MARK_COLOR = (255, 255, 255)

_WORDS = {0b00: [1, 0, 0, 0, 0], 0b01: [1, 0, 1, 1, 1],
          0b10: [0, 1, 0, 0, 1], 0b11: [0, 1, 1, 1, 0]}

_cache = {}


def aruco_bits(marker_id):
    """5x5 matrix (rows top to bottom) of the marker: 1 = light cell, 0 = dark."""
    # Why do we shift by 8, 6, 4, 2, 0 and then keep only 2 bits with & 0b11?
    return [_WORDS[(marker_id >> shift) & 0b11] for shift in (8, 6, 4, 2, 0)]


def _marker_image(team, robot_id):
    """The marker as printed, at 1 pixel = 5 mm: 16 x 16 pixels.

    1 px white margin + 2 px dark border + 5 cells of 2 px + 2 px border + 1 px margin.
    """
    dark, light = ARUCO_COLORS[team]
    img = pygame.Surface((16, 16))
    img.fill(MARGIN_COLOR)
    img.fill(dark, (1, 1, 14, 14))
    for row, bits in enumerate(aruco_bits(ARUCO_IDS[team][robot_id])):
        for col, bit in enumerate(bits):
            if bit:
                img.fill(light, (3 + 2 * col, 3 + 2 * row, 2, 2))
    return img


def aruco_surface(team, robot_id, size_px):
    """The marker ready to be drawn by rSoccer (robot at theta = 0).

    The top edge of the marker is the robot's front, so it points to +x, and a
    small white triangle in front of it shows where the robot is looking.
    """
    key = (team, robot_id, size_px)
    if key not in _cache:
        marker = pygame.transform.scale(_marker_image(team, robot_id), (size_px, size_px))
        marker = pygame.transform.rotate(marker, -90)      # top edge -> +x (the front)
        tip = max(3, size_px // 8)
        surf = pygame.Surface((size_px + 2 * tip, size_px + 2 * tip), pygame.SRCALPHA)
        surf.blit(marker, (tip, tip))
        mid, front = surf.get_height() / 2, tip + size_px
        pygame.draw.polygon(surf, FRONT_MARK_COLOR,
                            [(front, mid - tip), (front + tip, mid), (front, mid + tip)])
        # MatchVSS flips the whole window upside down after drawing. We flip
        # the marker first so that, after that second flip, it isn't mirrored.
        _cache[key] = pygame.transform.flip(surf, False, True)
    return _cache[key]


def draw_aruco_robot(screen, x, y, theta, team, robot_id, size_px):
    """Draws the robot centered at pixel (x, y), turned theta degrees."""
    # Same as rSoccer's VSSRobot: pygame turns counterclockwise, the field's y
    # grows downwards (before MatchVSS flips it), hence the minus sign.
    surf = pygame.transform.rotate(aruco_surface(team, robot_id, size_px), -theta)
    screen.blit(surf, surf.get_rect(center=(x, y)))
