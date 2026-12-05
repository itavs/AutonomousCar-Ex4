"""Extract blind annotation requests; never import or display algorithm predictions."""

import argparse
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from video_overlay.io import read_video

ROOT = Path(__file__).resolve().parents[1]


def prepare(output):
    protocol = json.loads((ROOT/'evaluation/protocol.json').read_text())
    manifest = json.loads((ROOT/'evaluation/source_manifest.json').read_text())
    (output/'source').mkdir(parents=True, exist_ok=True)
    (output/'grid').mkdir(exist_ok=True)
    samples = []
    try:
        font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 30)
    except OSError:
        font = ImageFont.load_default(size=30)
    for video, source in manifest['videos'].items():
        targets = [('evaluation',start+offset) for start,end in protocol['video_evaluation_windows'][video]
                   for offset in protocol['evaluation_offsets_s']]
        targets += [('development',t) for t in protocol['development_reference_times_s'].get(video,[])]
        metadata = []
        for s in read_video(ROOT/source['path']):
            metadata.append((s.index,s.pts,s.seconds))
        selected = {}
        for split, target in targets:
            frame, pts, actual = min(metadata,key=lambda item:(abs(item[2]-target),item[2]))
            sample_id = f'{video}-{split}-{target:05.2f}'
            selected.setdefault(frame,[]).append({'id':sample_id,'video':video,'split':split,
                'requested_s':target,'frame':frame,'pts':pts,'time_s':actual,
                'width':1920,'height':1080,'clarity':'UNREVIEWED',
                'points':[{'y':y,'center_x':None,'left_x':None,'right_x':None,
                           'reason':'UNREVIEWED','uncertainty_px':None,'adjacent':[]}
                          for y in protocol['reference_rows_px']]})
        for s in read_video(ROOT/source['path']):
            if s.index not in selected:
                continue
            source_image = s.frame.to_image()
            for row in selected[s.index]:
                source_image.save(output/'source'/f"{row['id']}.jpg",quality=95)
                grid = source_image.convert('RGBA')
                layer = Image.new('RGBA',grid.size)
                draw = ImageDraw.Draw(layer)
                for x in range(0,1920,120):
                    draw.line((x,0,x,1080),fill=(255,255,255,65),width=2)
                    if x%240==0:
                        draw.text((x+3,5),str(x),font=font,fill=(255,255,0,255),stroke_width=1,stroke_fill='black')
                for y in protocol['reference_rows_px']:
                    draw.line((0,y,1920,y),fill=(255,90,90,160),width=2)
                    draw.text((5,y-35),f'y={y}',font=font,fill='yellow',stroke_width=1,stroke_fill='black')
                Image.alpha_composite(grid,layer).convert('RGB').save(output/'grid'/f"{row['id']}.jpg",quality=95)
                samples.append(row)
    (output/'requests.json').write_text(json.dumps({'annotation_method':'Agent visual reference, algorithm hidden; provisional owner review required.',
                                                  'samples':samples},indent=2)+'\n')
    print(f'{len(samples)} blind source/grid frames and requests saved to {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'runs/task7-annotations')
    prepare(parser.parse_args().output)
