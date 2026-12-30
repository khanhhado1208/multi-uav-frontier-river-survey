"""Out-of-process SegFormer inference over JSON lines.

The checkpoint comes from SURVEY_WATER_CHECKPOINT and is loaded with
local_files_only, so nothing is fetched at mission time. Inference matches
what the M10 cross-validation scored: 512 px input, fp16, bilinear upsample
to the frame, argmax of the two-class head. The saved array is 1.0 for water.
"""

import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from transformers import AutoImageProcessor, SegformerForSemanticSegmentation

INPUT_SIZE = 512


def _checkpoint_digest(path):
    weights = sorted(Path(path).glob("*.safetensors")) or sorted(Path(path).glob("*.bin"))
    digest = hashlib.sha256()
    for f in weights:
        digest.update(f.read_bytes())
    return digest.hexdigest()[:16]


def run():
    checkpoint = os.environ["SURVEY_WATER_CHECKPOINT"]
    processor = AutoImageProcessor.from_pretrained(checkpoint, local_files_only=True)
    model = SegformerForSemanticSegmentation.from_pretrained(
        checkpoint, local_files_only=True
    ).cuda().eval()
    identity = dict(checkpoint=checkpoint, weights_sha256_16=_checkpoint_digest(checkpoint))
    mean = torch.tensor(processor.image_mean).view(1, 3, 1, 1).cuda()
    std = torch.tensor(processor.image_std).view(1, 3, 1, 1).cuda()

    for line in sys.stdin:
        request = json.loads(line)
        started = time.monotonic()
        image = Image.open(request["rgb_path"]).convert("RGB")
        x = torch.from_numpy(
            np.asarray(image.resize((INPUT_SIZE, INPUT_SIZE), Image.BILINEAR),
                       dtype=np.float32) / 255.0
        ).permute(2, 0, 1)[None].cuda()
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.float16):
            logits = model(pixel_values=(x - mean) / std).logits
        upsampled = torch.nn.functional.interpolate(
            logits.float(), size=image.size[::-1], mode="bilinear", align_corners=False
        )
        mask = (upsampled.argmax(1)[0] == 1).cpu().numpy().astype(np.float32)
        np.save(request["output_path"], mask)
        print(
            json.dumps(
                dict(
                    capture_identity=request["capture_identity"],
                    inference_seconds=time.monotonic() - started,
                    water_fraction=float(mask.mean()),
                    **identity,
                )
            ),
            flush=True,
        )


if __name__ == "__main__":
    run()
