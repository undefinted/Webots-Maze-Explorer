"""Blue-panel segmentation, shape template matching and temporal agreement."""
from collections import deque
from pathlib import Path
import numpy as np
from PIL import Image


def normalize(mask):
    yy, xx = np.where(mask)
    if not len(xx):
        return None
    crop = Image.fromarray(mask[yy.min():yy.max()+1, xx.min():xx.max()+1].astype('uint8')*255)
    scale = min(42/crop.width, 42/crop.height)
    crop = crop.resize((max(1, round(crop.width*scale)), max(1, round(crop.height*scale))), Image.Resampling.BILINEAR)
    canvas = Image.new('L', (48, 48))
    canvas.paste(crop, ((48-crop.width)//2, (48-crop.height)//2))
    return np.asarray(canvas, dtype=float)/255.


class SignReader:
    def __init__(self, folder):
        self.templates = []
        for number in range(12):
            rgb = np.asarray(Image.open(Path(folder) / f'sign_{number}.png').convert('RGB'))
            self.templates.append(normalize((rgb.min(axis=2) > 150)))
        self.recent = deque(maxlen=5)
        self.blue_visible = False
        self.last_debug = {}

    def detect(self, bgra, width, height):
        rgb = np.frombuffer(bgra, dtype=np.uint8).reshape(height, width, 4)[:, :, [2, 1, 0]]
        red, green, blue = [rgb[:, :, i].astype(float) for i in range(3)]
        # The sky is also blue. Require the stronger chroma of the supplied panels.
        mask = (blue > 25) & (blue > red*1.6+8) & (blue > green*1.7+6)
        yy, xx = np.where(mask)
        self.blue_visible = len(xx) >= 40
        self.last_debug = {'blue_pixels': int(len(xx)), 'rejection': 'none'}
        if len(xx) < 40:
            self.last_debug['rejection'] = 'insufficient_blue'
            self.recent.clear()
            return None
        x0, x1, y0, y1 = xx.min(), xx.max(), yy.min(), yy.max()
        w, h = x1-x0+1, y1-y0+1
        # Reject clipped panels: missing digit strokes must never be hallucinated.
        if w < 12 or h < 12 or x0 < 1 or y0 < 1 or x1 >= width-1 or y1 >= height-1 or not .55 < w/h < 1.7:
            self.last_debug.update(rejection='clipped_or_invalid_panel', bbox=[int(x0), int(y0), int(x1), int(y1)])
            self.recent.clear()
            return None
        patch = rgb[y0:y1+1, x0:x1+1]
        minimum = patch.min(axis=2).astype(float)
        maximum = patch.max(axis=2).astype(float)
        # North/west panels are shaded: white strokes can be only ~60/255.
        # Use achromaticity and panel-relative brightness instead of absolute white.
        white = minimum > max(12, float(np.percentile(maximum, 95))*.35)
        white &= maximum-minimum < maximum*.30
        shape = normalize(white)
        if shape is None:
            self.last_debug['rejection'] = 'no_achromatic_digit_pixels'
            return None
        scores = []
        for template in self.templates:
            # Soft Dice overlap penalizes both missing and extra strokes.
            scores.append(float(2*(shape*template).sum()/(np.square(shape).sum()+np.square(template).sum()+1e-9)))
        ranked = np.argsort(scores)
        number = int(ranked[-1])
        score, margin = scores[number], scores[number]-scores[int(ranked[-2])]
        self.last_debug.update(prediction=number, score=score, margin=margin)
        if score < .73 or margin < .055:
            self.last_debug['rejection'] = 'score_or_margin'
            self.recent.clear()
            return None
        self.recent.append(number)
        if len(self.recent) < 3 or sum(n == number for n in self.recent) < 3:
            return None
        return number, score
