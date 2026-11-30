"""Off the runtime path: export the official D-FINE-N COCO checkpoint (Apache-2.0, maintainers' statement in
Peterande/D-FINE#357) to a static batch-1 ONNX for a TensorRT engine built on the board. Python because the
exporter is PyTorch, a Python-only dependency; nothing here runs on the robot, and the app does not need
it: install.sh fetches the ONNX this script made.

The graph is the upstream deploy model plus its postprocessor (tools/deployment/export_onnx.py), with fixed
shapes: images [1,3,640,640] float RGB in 0..1 (a plain resize, no normalisation: tools/inference/torch_inf.py),
orig_target_sizes [1,2] int64 as (w, h); outputs the top 300 (label, box xyxy in orig_target_sizes pixels,
score).
"""

import hashlib
import os
import subprocess
import sys

import torch
import torch.nn as nn

root = os.path.dirname(os.path.abspath(__file__))
# The reviewed inputs, refused when they differ.
DFINE_COMMIT = '956d1709314c2c6a4df6f34de232054578a7449f'  # github.com/Peterande/D-FINE
CKPT_URL = 'https://github.com/Peterande/storage/releases/download/dfinev1.0/dfine_n_coco.pth'
CKPT_SHA256 = '41973938d2784d38a9836990d805b8392855ebf611aba55f0f7add90e110744c'
sys.path.insert(0, os.path.join(root, 'D-FINE'))
from src.core import YAMLConfig  # noqa: E402

ckpt = os.path.join(root, 'dfine_n_coco.pth')
head = subprocess.run(
    ['git', '-C', os.path.join(root, 'D-FINE'), 'rev-parse', 'HEAD'],
    capture_output=True,
    text=True,
    check=True,
).stdout.strip()
if head != DFINE_COMMIT:
    sys.exit(f'D-FINE checkout at {head}, reviewed {DFINE_COMMIT}')
dirty = subprocess.run(
    ['git', '-C', os.path.join(root, 'D-FINE'), 'status', '--porcelain'],
    capture_output=True,
    text=True,
    check=True,
).stdout.strip()
if dirty:
    sys.exit(f'the D-FINE checkout has local changes:\n{dirty}')
if hashlib.sha256(open(ckpt, 'rb').read()).hexdigest() != CKPT_SHA256:
    sys.exit(f'{ckpt} is not the reviewed checkpoint ({CKPT_URL}, sha256 {CKPT_SHA256})')
cfg = YAMLConfig(os.path.join(root, 'D-FINE/configs/dfine/dfine_hgnetv2_n_coco.yml'), resume=ckpt)
cfg.yaml_cfg['HGNetv2']['pretrained'] = False
state = torch.load(ckpt, map_location='cpu')
cfg.model.load_state_dict(state['ema']['module'] if 'ema' in state else state['model'])


class Deployed(nn.Module):
    def __init__(self):
        super().__init__()
        self.model = cfg.model.deploy()
        self.post = cfg.postprocessor.deploy()

    def forward(self, images, orig_target_sizes):
        return self.post(self.model(images), orig_target_sizes)


m = Deployed().eval()
x = torch.rand(1, 3, 640, 640)
size = torch.tensor([[640, 640]])
out = os.path.join(root, 'dfine_n_coco_640_b1.onnx')
with torch.no_grad():
    torch.onnx.export(
        m,
        (x, size),
        out,
        input_names=['images', 'orig_target_sizes'],
        output_names=['labels', 'boxes', 'scores'],
        opset_version=17,
        do_constant_folding=True,
    )
import onnx  # noqa: E402
import onnxsim

model, ok = onnxsim.simplify(out)
assert ok
onnx.checker.check_model(model)
onnx.save(model, out)
for p in (ckpt, out):
    print(os.path.basename(p), hashlib.sha256(open(p, 'rb').read()).hexdigest(), os.path.getsize(p))
print(
    'inputs',
    [(i.name, [d.dim_value for d in i.type.tensor_type.shape.dim]) for i in model.graph.input],
)
print(
    'outputs',
    [(o.name, [d.dim_value for d in o.type.tensor_type.shape.dim]) for o in model.graph.output],
)
