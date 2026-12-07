"""Verify a candidate using the patch and the pavement immediately surrounding it."""
import cv2
import numpy as np


def patch_image(image, box):
    h, w = image.shape[:2]
    x1, y1, x2, y2 = box * [w, h, w, h]
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    # Include both the boundary and the near surroundings. Keep aspect changes bounded.
    dw, dh = max(12.,float(x2-x1)*1.65), max(12.,float(y2-y1)*1.65)
    dw, dh = max(dw, dh*.7), max(dh, dw*.62)
    xa, ya = max(0, int(cx-dw/2)), max(0, int(cy-dh/2))
    xb, yb = min(w, int(np.ceil(cx+dw/2))), min(h, int(np.ceil(cy+dh/2)))
    if xb <= xa or yb <= ya:
        return np.zeros((80,80,3),np.uint8)
    return cv2.resize(image[ya:yb, xa:xb], (80,80), interpolation=cv2.INTER_LINEAR)


def combine_scores(original, verifier, weight):
    # Interpolate log odds. Either model can influence a borderline proposal.
    a, b = np.clip([original,verifier], .0001, .9999)
    odds = (1-weight)*np.log(a/(1-a)) + weight*np.log(b/(1-b))
    return float(1/(1+np.exp(-odds)))


class PatchScorer:
    def __init__(self, filename, weight):
        self.net = cv2.dnn.readNetFromONNX(str(filename))
        self.weight = weight
        self.batch_supported = True

    def probability(self, patch):
        blob = cv2.dnn.blobFromImage(patch, 1/255., swapRB=True)
        self.net.setInput(blob)
        logit = float(self.net.forward().ravel()[0])
        return float(1/(1+np.exp(-np.clip(logit,-50,50))))

    def probabilities(self, patches):
        if len(patches) < 2 or not self.batch_supported:
            return [self.probability(patch) for patch in patches]
        try:
            self.net.setInput(cv2.dnn.blobFromImages(patches, 1/255., swapRB=True))
            logits = self.net.forward().reshape(-1).astype(np.float64)
            if len(logits) == len(patches):
                return 1/(1+np.exp(-np.clip(logits,-50,50)))
        except cv2.error:
            pass
        self.batch_supported = False
        return [self.probability(patch) for patch in patches]

    def apply(self, image, candidates, threshold):
        patches = [patch_image(image, box) for _, box in candidates]
        ranked = []
        for (score, box), probability in zip(candidates,self.probabilities(patches)):
            revised = combine_scores(score, probability, self.weight)
            if revised >= threshold:
                ranked.append((revised, box))
        return sorted(ranked, key=lambda x: -x[0])
