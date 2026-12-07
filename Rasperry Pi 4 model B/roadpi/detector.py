"""Float32 pothole inference with the bundled OpenCV DNN model."""
import json
from pathlib import Path

import cv2
import numpy as np

from patch_score import PatchScorer

HEADS = [name for i in range(3) for name in (f"box{i}", f"score{i}")]


def input_image(bgr, config):
    height, width = bgr.shape[:2]
    cut = int(height * config["top_crop"])
    size = (config["width"], config["height"])
    image = cv2.resize(bgr[cut:], size, interpolation=cv2.INTER_AREA)
    if config.get("rgb565"):
        image[:, :, ::2] = (image[:, :, ::2] & 248) | (image[:, :, ::2] >> 5)
        image[:, :, 1] = (image[:, :, 1] & 252) | (image[:, :, 1] >> 6)
    return image, cut / height


def unpack(outputs, config, top, threshold):
    scores, boxes = [], []
    dims = np.float32([config["width"], config["height"]] * 2)
    for level, stride in enumerate((8, 16, 32)):
        distances, logits = outputs[2 * level:2 * level + 2]
        probs = 1 / (1 + np.exp(-np.clip(logits[0, 0], -80, 80)))
        y, x = np.where(probs >= threshold)
        if x.size:
            center = np.column_stack((x, y)).astype(np.float32) + 0.5
            edge = distances[0][:, y, x].T
            corners = np.column_stack((center - edge[:, :2], center + edge[:, 2:]))
            norm = np.clip(corners * stride / dims, 0, 1)
            norm[:, 1::2] = top + norm[:, 1::2] * (1 - top)
            valid = (norm[:, 2:] > norm[:, :2]).all(axis=1)
            boxes.append(norm[valid])
            scores.append(probs[y, x][valid])
    if not boxes:
        return []
    boxes, scores = np.concatenate(boxes), np.concatenate(scores)
    order = np.argsort(-scores, kind="stable")
    areas = np.prod(boxes[:, 2:] - boxes[:, :2], axis=1)
    selected = []
    while order.size and len(selected) < 8:
        index = order[0]
        box = boxes[index]
        selected.append((float(scores[index]), box))
        others = order[1:]
        intersection = np.maximum(0, np.minimum(box[2:], boxes[others, 2:]) -
                                  np.maximum(box[:2], boxes[others, :2])).prod(axis=1)
        iou = intersection / np.maximum(areas[index] + areas[others] - intersection, 1e-9)
        order = others[iou <= 0.45]
    return selected


class Detector:
    def __init__(self, folder, profile=None):
        folder = Path(folder)
        spec = json.loads((folder / "models.json").read_text())
        self.name = profile or spec["default"]
        self.config = spec["profiles"][self.name]
        self.threshold = self.config["threshold"]
        verifier = self.config.get("verifier")
        self.verifier = (PatchScorer(folder / verifier, self.config["verifier_weight"])
                         if verifier else None)
        self.net = cv2.dnn.readNetFromONNX(str(folder / self.config["file"]))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

    def predict(self, image, threshold=None):
        prepared, top = input_image(image, self.config)
        blob = cv2.dnn.blobFromImage(prepared, 1 / 255., swapRB=True)
        self.net.setInput(blob)
        cutoff = self.threshold if threshold is None else threshold
        candidates = unpack(self.net.forward(HEADS), self.config, top,
                            0.025 if self.verifier else cutoff)
        if self.verifier:
            return self.verifier.apply(image, candidates, cutoff)
        return candidates
