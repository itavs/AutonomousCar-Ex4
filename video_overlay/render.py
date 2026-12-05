"""Draw diagnostic estimates on the original frame without changing dimensions."""

from PIL import Image, ImageDraw, ImageFont


def overlay(image, result, frame_index, timestamp):
    canvas = Image.fromarray(image)
    draw = ImageDraw.Draw(canvas)
    w, h = canvas.size
    sx, sy = w/320, h/180
    # No center is drawn for INVALID, even if a caller retained candidate points.
    if result.status != 'INVALID':
        for previous, point in zip(result.centers, result.centers[1:]):
            x, y, inferred = previous
            xx, yy, next_inferred = point
            color = (255, 170, 20) if inferred or next_inferred else (255, 240, 0)
            draw.line(((x+.5)*sx-.5, (y+.5)*sy-.5,
                       (xx+.5)*sx-.5, (yy+.5)*sy-.5), fill=color, width=max(2, w//320))
    size = max(13, w//48)
    try:
        font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', size)
    except OSError:
        font = ImageFont.load_default(size=size)
    color = {'VALID': (120, 255, 140), 'PARTIAL': (255, 190, 40), 'INVALID': (255, 100, 100)}[result.status]
    wheel = 'N/A' if result.wheel is None else f'{result.wheel:.1f}%'
    lines = [f'{result.status}  Wheel: {wheel}  Speed: {result.speed:.1f}%',
             f'Frame {frame_index}  t={timestamp:.3f}s  rows={result.rows_used}/{result.rows_total}',
             'VIDEO ESTIMATES - NOT PHYSICAL ACTUATION']
    for i, text in enumerate(lines):
        y = 8+i*(size+6)
        box = draw.textbbox((8,y), text, font=font)
        draw.rectangle((4,y-2,min(w-1,box[2]+8),box[3]+3), fill=(12,17,24))
        draw.text((8,y), text, fill=color if i==0 else 'white', font=font)
    return canvas
