"""Lossless instance PNGs whose upper bytes display a class palette."""
from pathlib import Path

import numpy as np
import yaml

ENCODING = "color_instance_png16"
UNKNOWN = 255
PALETTE = np.zeros((256, 3), dtype=np.uint16)
COLORS = yaml.safe_load(Path(__file__).with_name("collection.yaml").read_text())["preview_colors_bgr"]
for class_id, color in COLORS.items():
    PALETTE[class_id] = color
PALETTE[UNKNOWN] = (230, 75, 230)


def colorize(packed, colors=PALETTE):
    """Encode BGR8 data [class, instance high, instance low] in BGR16."""
    classes = packed[:, :, 0]
    display = colors[classes].copy()
    for first, second in ((np.s_[:-1, :], np.s_[1:, :]), (np.s_[:, :-1], np.s_[:, 1:])):
        left, right = packed[first], packed[second]
        edge = ((left[:, :, 0] != 0) & (left[:, :, 0] == right[:, :, 0])
                & np.any(left[:, :, 1:] != right[:, :, 1:], axis=2))
        display[first][edge] = (250, 250, 250)
    return (display.astype(np.uint16) << 8) | packed


def unpack(image):
    """Read color-readable PNG data and historical packed BGR8 maps."""
    if image is None or image.ndim != 3 or image.shape[2] != 3:
        return None
    if image.dtype == np.uint16:
        return image.astype(np.uint8)
    return image if image.dtype == np.uint8 else None
