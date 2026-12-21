"""
What a hot region is: the YOLO classifier trained by training/train_classifier.py.

observe() turns the RGB crops of one frame into class probabilities; decide() combines all the
sightings of one track into a label and a confidence.
"""
import json
import os

import numpy as np
import onnxruntime
from PIL import Image


def preprocess(picture, size):
    """Model input from an RGB crop, made exactly as training/train_classifier.py makes it."""
    image = Image.fromarray(picture).resize((size, size), Image.BILINEAR)
    return np.asarray(image, np.float32).transpose(2, 0, 1) / 255.0


class YoloClassifier:
    """Run the exported ONNX model of a folder holding model.onnx and model.json."""

    def __init__(self, folder, threads=1):
        with open(os.path.join(folder, 'model.json')) as f:
            meta = json.load(f)
        self.labels = tuple(meta['classes'])      # in the order of the model outputs
        self.size = int(meta['imgsz'])
        options = onnxruntime.SessionOptions()
        # The simulator needs this CPU too: few threads, and no busy waiting between frames.
        options.intra_op_num_threads = threads
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = onnxruntime.InferenceSession(
            os.path.join(folder, 'model.onnx'), options, providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0].name

    def observe(self, pictures):
        """Return class probabilities, one row for each RGB crop (uint8, height x width x 3)."""
        if not pictures:
            return np.zeros((0, len(self.labels)), np.float32)
        batch = np.stack([preprocess(p, self.size) for p in pictures])
        return self.session.run(None, {self.input: batch})[0]

    def decide(self, evidence):
        """Return (label, confidence) of a track: the best mean probability of its sightings."""
        mean = np.mean(np.asarray(evidence), axis=0)
        best = int(np.argmax(mean))
        return self.labels[best], float(mean[best])
