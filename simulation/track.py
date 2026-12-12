"""Independently drawn synthetic artwork; no lecturer images or stock pixels."""

import math

import numpy as np
from PIL import Image, ImageDraw

from .tracks import LEGACY_INFIELD_GEOMETRY


def road_geometry(track):
    """Centerline in texture pixels and asphalt width for each drawn circuit."""
    angle = np.linspace(0, 2 * math.pi, 1601)
    c, s = np.cos(angle), np.sin(angle)
    exponent, width = {
        'waveshare': (.60, 134),
        'sweeping-oval': (.86, 138),
        'offset-loop': (.67, 138),
        'infield-bend': (.72, 150),
        LEGACY_INFIELD_GEOMETRY: (.63, 150),
        'short-loop': (.68, 146),
    }[track]
    x = 512 + 386 * np.sign(c) * abs(c)**exponent
    y = 523 + 361 * np.sign(s) * abs(s)**exponent
    if track == 'offset-loop':
        x += 52 * ((1+s)/2)**2
    elif track == 'infield-bend':
        # Keep the southern spawn and tangent while reshaping both long sides.
        x = 512 + 400 * np.sign(c) * abs(c)**exponent
        y = 546 + 384 * np.sign(s) * abs(s)**exponent
        x += 35 * np.maximum(-c, 0)**5 * (.65 + .35*s)
        infield = np.clip((x-157)/710, 0, 1)
        return_bend = np.clip((x-565)/315, 0, 1)
        y -= 148 * np.sin(np.pi*infield)**2 * (s > 0)
        y -= 48 * np.sin(np.pi*return_bend)**2 * (s < 0)
    elif track == LEGACY_INFIELD_GEOMETRY:
        x += 82 * np.maximum(-c, 0)**5 * (.65 + .35*s)
    elif track == 'short-loop':
        y -= 78 * np.maximum(s, 0)**2
    return np.column_stack((x, y)), width


def make_texture(track='waveshare'):
    """Keep the stock oval's approximate footprint and add a visual distractor road."""
    rng = np.random.default_rng(4)
    base = np.full((1024, 1024, 3), [194, 170, 112], dtype=np.int16)
    base += rng.integers(-3, 4, (1024, 1024, 1))
    image = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((230, 290, 790, 760), radius=150, fill=(91, 139, 57))
    geometry, width = road_geometry(track)
    if track == 'waveshare':
        # Retain pixel-identical artwork for the frozen default setup.
        points = [(512 + 386 * math.copysign(abs(math.cos(a)) ** .6, math.cos(a)),
                   523 + 361 * math.copysign(abs(math.sin(a)) ** .6, math.sin(a)))
                  for a in np.linspace(0, 2 * math.pi, 1601)]
    else:
        points = [tuple(point) for point in geometry]

    def road(path, width):
        for radius, color in [((width+12)//2, (238, 238, 225)), (width//2, (27, 31, 39))]:
            if track == 'infield-bend':
                # Dense circular stamps form a continuous, constant-width road on tight bends.
                for x, y in path:
                    draw.ellipse((x-radius, y-radius, x+radius, y+radius), fill=color)
            else:
                draw.line(path, fill=color, width=2*radius, joint="curve")
        distance = 0.0
        for a, b in zip(path, path[1:]):
            if distance % 43 < 21:
                draw.line([a, b], fill=(238, 238, 226), width=7)
            distance += math.dist(a, b)

    # Painted visual distraction only: this does not change the simulator's route nodes.
    nearby = [(280 + 465 * t, 520 + 120 * math.sin(t * math.pi * 2))
              for t in np.linspace(0, 1, 600)]
    if track != 'waveshare':
        road(points, width)
        return image
    road(nearby, 86)
    road(points, width)
    for i in range(0, len(points) - 1, 12):
        x, y = points[i]
        dx, dy = x - 512, y - 523
        if abs(dx) > 250 and abs(dy) > 210:
            length = math.hypot(dx, dy)
            px, py = x + 77 * dx / length, y + 77 * dy / length
            color = (195, 42, 38) if (i // 12) % 2 else (242, 242, 228)
            draw.ellipse((px - 7, py - 7, px + 7, py + 7), fill=color)
    for y in range(470, 655, 18):
        draw.rectangle((197, y, 208, y + 17),
                       fill=(226, 190, 39) if y // 18 % 2 else (20, 23, 28))
    for y in range(2):
        for x in range(8):
            color = (240, 240, 230) if (x + y) % 2 else (20, 22, 25)
            draw.rectangle((62 + x * 16, 700 + y * 12,
                            77 + x * 16, 711 + y * 12), fill=color)
    return image
