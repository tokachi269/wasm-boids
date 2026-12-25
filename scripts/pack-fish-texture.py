# 魚の画像を縮めてWebPにする。使い方は pack-fish-model.mjs を参照。
import io
import sys

import numpy as np
from PIL import Image

WIDTH = 640
QUALITY = 72

image = Image.open(io.BytesIO(sys.stdin.buffer.read())).convert("RGBA")
size = (WIDTH, round(WIDTH * image.size[1] / image.size[0]))
pixels = np.asarray(image).astype(np.float32)
premultiplied = np.dstack([pixels[..., :3] * pixels[..., 3:] / 255, pixels[..., 3]])
channels = [
    np.asarray(Image.fromarray(premultiplied[..., k]).resize(size, Image.LANCZOS)) for k in range(4)
]
alpha = np.clip(channels[3], 0, 255)
rgb = np.clip(np.dstack(channels[:3]) / np.maximum(alpha / 255, 1e-3)[..., None], 0, 255)

# 透明な部分へ隣の色を広げ、ひれの縁が暗くならないようにする。
known = alpha > 40
rgb[~known] = 0
for _ in range(24):
    total = np.zeros_like(rgb)
    count = np.zeros(alpha.shape, np.float32)
    for shift in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        total += np.roll(rgb * known[..., None], shift, (0, 1))
        count += np.roll(known, shift, (0, 1))
    spread = ~known & (count > 0)
    rgb[spread] = total[spread] / count[spread][:, None]
    known |= spread
rgb[~known] = rgb[known].mean(0)

output = io.BytesIO()
Image.fromarray(np.dstack([rgb, alpha]).round().astype(np.uint8), "RGBA").save(
    output, "WEBP", quality=QUALITY, alpha_quality=60, method=6, exact=True
)
sys.stdout.buffer.write(output.getvalue())
