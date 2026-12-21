#!/usr/bin/env python3
"""
Train the human / animal / other classifier (YOLO classification). Run on Colab or Kaggle.

    pip install ultralytics==8.4.224 onnx onnxslim onnxruntime
    python train_classifier.py --data aksa_crops_v1.zip --out run1

--data is the crop dataset made by tools/generate_dataset.py, as a zip or an unpacked folder.
The script trains on train/, picks the best epoch on val/, exports that model to ONNX and
scores the ONNX file on test/ with the same preprocessing the drone code will use. The result
to bring back is OUT/aksa_classifier.zip.

If the session is cut off during training, run the same command again with --resume.
To only export and score existing weights: --weights OUT/train/weights/best.pt
"""
import argparse
import collections
import json
from pathlib import Path
import shutil
import zipfile

import numpy as np
from PIL import Image

LABELS = ('animal', 'human', 'other')   # the order of the model outputs (folder names, sorted)
SIZE_RULE_M2 = 0.8                      # the temporary classifier in perception_node
# Settings that differ from the Ultralytics defaults, because targets are only a few pixels:
AUGMENTATION = {
    'fliplr': 0.5,
    'flipud': 0.5,     # seen from straight above, any direction can be "up"
    'erasing': 0.0,    # the default 0.4 can blank out the whole target
    'scale': 0.25,     # crops keep at least 75 % of the picture (default: 50 %)
}


def prepare_data(source, unpack_to):
    """Return the dataset folder, unpacking a zip to local disk first."""
    source = Path(source).resolve()
    if source.suffix == '.zip':
        folder = Path(unpack_to).resolve()
        if not (folder / 'samples.jsonl').is_file():
            print(f'Unpacking {source} to {folder}', flush=True)
            with zipfile.ZipFile(source) as archive:
                archive.extractall(folder)
    else:
        folder = source
    found = [p.parent for p in [folder / 'samples.jsonl', *folder.glob('*/samples.jsonl')]
             if p.is_file()]
    if not found:
        raise SystemExit(f'No samples.jsonl in {folder}: is this the crop dataset?')
    folder = found[0]
    for split in ('train', 'val', 'test'):
        counts = {label: len(list((folder / split / label).glob('*.png'))) for label in LABELS}
        print(f'{split}: {counts}', flush=True)
        if min(counts.values()) == 0:
            raise SystemExit(f'{folder / split} lacks images of at least one class')
    return folder


def train(args, data, out):
    from ultralytics import YOLO
    last = out / 'train' / 'weights' / 'last.pt'
    if args.resume:
        if not last.is_file():
            raise SystemExit(f'Nothing to resume: {last} does not exist')
        YOLO(str(last)).train(resume=True)
    else:
        if last.is_file():
            raise SystemExit(f'{out} already holds a training run: add --resume, or use '
                             'another --out')
        YOLO(args.model).train(
            data=str(data), imgsz=args.imgsz, epochs=args.epochs, patience=args.patience,
            batch=args.batch, project=str(out), name='train', exist_ok=True, seed=0,
            **AUGMENTATION)
    return out / 'train' / 'weights' / 'best.pt'


def export(weights, imgsz, folder):
    """Export to ONNX (any batch size) and return the path and the class names."""
    from ultralytics import YOLO
    local = folder / 'best.pt'
    if local.resolve() != Path(weights).resolve():
        shutil.copy2(weights, local)
    model = YOLO(str(local))
    names = [model.names[i] for i in range(len(model.names))]
    if tuple(names) != LABELS:
        raise SystemExit(f'The model predicts {names}, expected {list(LABELS)}')
    exported = Path(model.export(format='onnx', imgsz=imgsz, opset=17, dynamic=True,
                                 simplify=True, device='cpu'))
    target = folder / 'model.onnx'
    exported.replace(target)
    return target, names


def preprocess(path, size):
    """Turn a crop file into model input: RGB, bilinear resize to size x size, 0..1, CHW."""
    image = Image.open(path).convert('RGB').resize((size, size), Image.BILINEAR)
    return np.asarray(image, np.float32).transpose(2, 0, 1) / 255.0


def predict(onnx_path, files, size, batch=64):
    """Class probabilities, one row per file."""
    import onnxruntime
    session = onnxruntime.InferenceSession(str(onnx_path), providers=['CPUExecutionProvider'])
    name = session.get_inputs()[0].name
    rows = []
    for start in range(0, len(files), batch):
        images = np.stack([preprocess(f, size) for f in files[start:start + batch]])
        rows.append(session.run(None, {name: images})[0])
    return np.concatenate(rows)


def share(flags):
    return float(np.mean(flags)) if len(flags) else float('nan')


def score(samples, predicted, trained_models):
    """Text report and numbers for one split; predicted holds one label per sample."""
    truth = [s['label'] for s in samples]
    right = np.array([p == t for p, t in zip(predicted, truth)])
    rule = np.array([('animal' if s['area_m2'] >= SIZE_RULE_M2 else 'human') == s['label']
                     for s in samples])
    matrix = collections.Counter(zip(truth, predicted))
    lines = [f'{len(samples)} crops, accuracy {share(right):.1%}', '',
             'true \\ predicted' + ''.join(f'{label:>9}' for label in LABELS)]
    for t in LABELS:
        lines.append(f'{t:<16}' + ''.join(f'{matrix[(t, p)]:>9}' for p in LABELS))
    numbers = {'accuracy': share(right), 'classes': {}}
    lines.append('')
    for label in LABELS:
        precision = matrix[(label, label)] / max(sum(matrix[(t, label)] for t in LABELS), 1)
        recall = matrix[(label, label)] / max(sum(matrix[(label, p)] for p in LABELS), 1)
        numbers['classes'][label] = {'precision': precision, 'recall': recall}
        lines.append(f'{label:<7} precision {precision:6.1%}   recall {recall:6.1%}')

    def group(title, chosen):
        if chosen.any():
            lines.append(f'{title:<30}{int(chosen.sum()):>6}{share(right[chosen]):>9.1%}'
                         f'{share(rule[chosen]):>11.1%}')

    lines += ['', f"{'correct, by group':<30}{'crops':>6}{'model':>9}{'size rule':>11}"]
    labels = np.array(truth)
    seen = np.array([s['model'] in trained_models for s in samples])
    group('people used in training', (labels == 'human') & seen)
    group('people never seen', (labels == 'human') & ~seen)
    group('animals used in training', (labels == 'animal') & seen)
    group('animals never seen', (labels == 'animal') & ~seen)
    group('warm rocks', labels == 'other')
    pixels = np.array([s['pixels'] for s in samples])
    lines.append('')
    for title, chosen in (('under 10 hot pixels', pixels < 10),
                          ('10 to 29 hot pixels', (pixels >= 10) & (pixels < 30)),
                          ('30 hot pixels or more', pixels >= 30)):
        group(title, chosen)
    lines.append('')
    models = np.array([s['model'] for s in samples])
    for model in sorted(set(models)):
        group(model + ('' if model in trained_models or model == 'warm_rock'
                       else ' (unseen)'), models == model)
    return '\n'.join(lines), numbers


def main():
    ap = argparse.ArgumentParser(description='Train and export the AKSA crop classifier.')
    ap.add_argument('--data', required=True, help='dataset zip or folder')
    ap.add_argument('--out', required=True, help='results folder (on Drive, to survive cut-offs)')
    ap.add_argument('--unpack-to', default='aksa_data', help='where a zip is unpacked')
    ap.add_argument('--model', default='yolo26n-cls.pt', help='pretrained starting point')
    ap.add_argument('--imgsz', type=int, default=128, help='model input size, pixels')
    ap.add_argument('--epochs', type=int, default=60)
    ap.add_argument('--patience', type=int, default=15,
                    help='stop after this many epochs without a better val score')
    ap.add_argument('--batch', type=int, default=128)
    ap.add_argument('--resume', action='store_true', help='continue an interrupted training')
    ap.add_argument('--weights', help='skip training: export and score these weights')
    args = ap.parse_args()

    data = prepare_data(args.data, args.unpack_to)
    out = Path(args.out).resolve()
    bundle = out / 'aksa_classifier'
    weights = Path(args.weights) if args.weights else train(args, data, out)
    if args.resume or args.weights:
        # the input size belongs to the weights, not to this command line
        import torch
        saved = torch.load(weights, map_location='cpu', weights_only=False)
        args.imgsz = int(saved.get('train_args', {}).get('imgsz', args.imgsz))
    bundle.mkdir(parents=True, exist_ok=True)
    onnx_path, names = export(weights, args.imgsz, bundle)

    with open(data / 'samples.jsonl') as f:
        samples = [json.loads(line) for line in f]
    trained_models = {s['model'] for s in samples if s['split'] == 'train'}
    report, metrics = [], {}
    for split in ('val', 'test'):
        mine = [s for s in samples if s['split'] == split]
        probabilities = predict(onnx_path, [data / s['file'] for s in mine], args.imgsz)
        text, metrics[split] = score(mine, [names[i] for i in probabilities.argmax(1)],
                                     trained_models)
        report.append(f'===== {split} (ONNX model, single crops) =====\n{text}')
    report = '\n\n'.join(report) + '\n'
    print('\n' + report)
    (bundle / 'report.txt').write_text(report)

    import ultralytics
    with open(bundle / 'model.json', 'w') as f:
        json.dump({
            'classes': names, 'imgsz': args.imgsz,
            'input': 'float32 NCHW, RGB, 0..1, bilinear resize of the square crop to imgsz',
            'output': 'class probabilities',
            'ultralytics': ultralytics.__version__,
            'trained_models': sorted(trained_models), 'metrics': metrics}, f, indent=1)
    for name in ('args.yaml', 'results.csv', 'results.png', 'confusion_matrix_normalized.png'):
        if (out / 'train' / name).is_file():
            (bundle / 'training').mkdir(exist_ok=True)
            shutil.copy2(out / 'train' / name, bundle / 'training' / name)
    archive = shutil.make_archive(str(bundle), 'zip', root_dir=out, base_dir=bundle.name)
    print(f'Done. Bring this file back: {archive}')


if __name__ == '__main__':
    main()
