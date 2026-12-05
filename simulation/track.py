"""Independently drawn synthetic artwork; no lecturer images or stock pixels."""

import math

import numpy as np
from PIL import Image, ImageDraw


def make_texture():
    """Keep the stock oval's approximate footprint and add a visual distractor road."""
    rng = np.random.default_rng(4)
    base = np.full((1024, 1024, 3), [194, 170, 112], dtype=np.int16)
    base += rng.integers(-3, 4, (1024, 1024, 1))
    image = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((230, 290, 790, 760), radius=150, fill=(91, 139, 57))
    points = []
    for angle in np.linspace(0, 2 * math.pi, 1601):
        c, s = math.cos(angle), math.sin(angle)
        points.append((512 + 386 * math.copysign(abs(c) ** .6, c),
                       523 + 361 * math.copysign(abs(s) ** .6, s)))

    def road(path, width):
        draw.line(path, fill=(238, 238, 225), width=width + 12, joint="curve")
        draw.line(path, fill=(27, 31, 39), width=width, joint="curve")
        distance = 0.0
        for a, b in zip(path, path[1:]):
            if distance % 43 < 21:
                draw.line([a, b], fill=(238, 238, 226), width=7)
            distance += math.dist(a, b)

    # Painted visual distraction only: this does not change the simulator's route nodes.
    nearby = [(280 + 465 * t, 520 + 120 * math.sin(t * math.pi * 2))
              for t in np.linspace(0, 1, 600)]
    road(nearby, 86)
    road(points, 134)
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
