"""Score labeled camera photos with the same detector code and cutoff as the server."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from detector import Detector


def match(predictions, truth):
    available = truth.copy()
    count = 0
    for _, box in predictions:
        if len(available) == 0:
            break
        inter = np.maximum(0, np.minimum(box[2:],available[:,2:]) -
                           np.maximum(box[:2],available[:,:2])).prod(axis=1)
        union = np.prod(box[2:]-box[:2]) + np.prod(available[:,2:]-available[:,:2],axis=1) - inter
        iou = inter / np.maximum(union,1e-9)
        best = int(iou.argmax())
        if iou[best] >= .5:
            count += 1
            available = np.delete(available,best,axis=0)
    return count


def score(detector, manifest):
    rows = json.loads(manifest.read_text())
    if not rows:
        raise ValueError("The manifest contains no photos")
    positive = negative = tp = fp = labeled = predicted = matched = localized = 0
    seen = set()
    for row in rows:
        path = (manifest.parent / row["image"]).resolve()
        if path in seen:
            raise ValueError(f"Duplicate photo entry: {path}")
        seen.add(path)
        img = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if img is None:
            raise ValueError(f"Cannot open {path}")
        truth = np.asarray(row["boxes"], dtype=np.float32).reshape(-1,4)
        if not np.isfinite(truth).all() or np.any((truth<0)|(truth>1)) or np.any(truth[:,2:] <= truth[:,:2]):
            raise ValueError(f"Invalid normalized box in {path}")
        picks = detector.predict(img)
        hits = match(picks,truth)
        positive += int(bool(len(truth)))
        negative += int(not len(truth))
        tp += int(bool(len(truth)) and bool(picks))
        fp += int(not len(truth) and bool(picks))
        labeled += len(truth)
        predicted += len(picks)
        matched += hits
        localized += int(hits>0)
    def rate(a,b):
        return a/b if b else None
    return dict(images=len(rows), positive_frames=positive, negative_frames=negative, alerted_positive=tp,
                false_alerts=fp, localized=localized, matched_boxes=matched, predicted_boxes=predicted,
                labeled_boxes=labeled, accuracy=rate(tp+negative-fp,len(rows)), alert_precision=rate(tp,tp+fp),
                alert_recall=rate(tp,positive), fpr=rate(fp,negative), precision=rate(matched,predicted),
                recall=rate(matched,labeled), alert_f1=rate(2*tp,tp+fp+positive),
                box_f1=rate(2*matched,predicted+labeled))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    profiles=json.loads((Path(__file__).resolve().parent/"models/models.json").read_text())["profiles"]
    parser.add_argument("--profile", choices=profiles)
    args=parser.parse_args()
    cv2.setNumThreads(3)
    detector=Detector(Path(__file__).resolve().parent/"models",args.profile)
    print(json.dumps(score(detector,args.manifest),indent=2))
