"""PyTorch readers for the exported U-Net and Mask R-CNN datasets."""
from collections import defaultdict
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset


def rgb_tensor(path):
    pixels = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if pixels is None:
        raise FileNotFoundError(path)
    rgb = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
    return torch.from_numpy(rgb).permute(2, 0, 1).float().div_(255)


def decode_rle(segmentation):
    height, width = segmentation["size"]
    runs = np.array(segmentation["counts"], dtype=np.int64)
    if np.any(runs < 0) or runs.sum() != height * width:
        raise ValueError("Invalid uncompressed COCO mask RLE")
    values = np.arange(len(runs), dtype=np.uint8) % 2
    return np.repeat(values, runs).reshape((height, width), order="F")


class UNetDataset(Dataset):
    """Return paired RGB and binary or semantic targets padded to 640×640."""

    def __init__(self, root, split, session=None, *, semantic=False):
        self.root = Path(root)
        self.semantic = semantic
        with (self.root / "split_manifest.jsonl").open(encoding="utf-8") as manifest:
            rows = [json.loads(line) for line in manifest]
        self.pairs = [row for row in rows if row["split"] == split
                      and (session is None or session == row["session_id"])]
        if not self.pairs:
            raise ValueError(f"No U-Net pairs for {split}, session={session}")

    def __len__(self):
        return len(self.pairs)

    def __getitem__(self, index):
        pair = self.pairs[index]
        image = rgb_tensor(self.root / pair["image"])
        path = self.root / pair["semantic_mask" if self.semantic else "mask"]
        mask = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        height, width = image.shape[-2:]
        if mask is None or mask.shape != (height, width) or max(height, width) != 640:
            raise ValueError(f"Invalid exported mask: {path}")
        left, top = (640 - width) // 2, (640 - height) // 2
        pad = (left, 640 - width - left, top, 640 - height - top)
        if self.semantic:
            target = torch.from_numpy(mask).long()
            return torch.nn.functional.pad(image, pad), torch.nn.functional.pad(target, pad, value=255)
        target = torch.from_numpy(mask == 255).float().unsqueeze(0)
        return torch.nn.functional.pad(image, pad), torch.nn.functional.pad(target, pad)


class MaskRCNNDataset(Dataset):
    """Read COCO export as TorchVision targets, including empty background targets."""

    def __init__(self, root, split):
        self.root = Path(root)
        with (self.root / "coco" / f"instances_{split}.json").open(encoding="utf-8") as stream:
            coco = json.load(stream)
        self.images = coco["images"]
        self.annotations = defaultdict(list)
        for row in coco["annotations"]:
            self.annotations[row["image_id"]].append(row)

    def __len__(self):
        return len(self.images)

    def __getitem__(self, index):
        row = self.images[index]
        image = rgb_tensor(self.root / row["file_name"])
        instances = self.annotations[row["id"]]
        height, width = row["height"], row["width"]
        boxes = []
        masks = []
        for obj in instances:
            x, y, w, h = obj["bbox"]
            boxes.append([x, y, x + w, y + h])
            masks.append(decode_rle(obj["segmentation"]))
        target = {
            "image_id": torch.tensor(row["id"], dtype=torch.int64),
            "boxes": torch.tensor(boxes, dtype=torch.float32).reshape(-1, 4),
            "labels": torch.tensor([obj["category_id"] for obj in instances], dtype=torch.int64),
            "masks": torch.from_numpy(np.stack(masks) if masks else np.empty((0, height, width), np.uint8)),
            "area": torch.tensor([obj["area"] for obj in instances], dtype=torch.float32),
            "iscrowd": torch.tensor([obj["iscrowd"] for obj in instances], dtype=torch.int64),
        }
        return image, target


def detection_collate(batch):
    return tuple(zip(*batch))
