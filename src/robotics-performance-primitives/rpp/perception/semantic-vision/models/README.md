# Models

No checkpoint, ONNX file, OpenVINO IR, dataset, or compiled cache is distributed in this
repository. `yolo26_sources.lock.json` records pinned public checkpoint identifiers, byte counts,
SHA-256 digests, and license declarations. `model_generation.requirements.txt` pins the offline
export toolchain.

## Generating runtime models

From the repository root, generate the OpenVINO runtime artifacts into a site or local directory:

```bash
deployment/scripts/generate_semantic_models.sh \
  --accept-model-license=AGPL-3.0 \
  --output sites/<site>/models/semantic
```

Passing `--accept-model-license=AGPL-3.0` explicitly acknowledges the AGPL-3.0 license declared in
`yolo26_sources.lock.json` before any download occurs and does not grant redistribution rights.

The generator pins and verifies the `n` and `x` checkpoints and produces the three `runtime_ready`
OpenVINO FP16 artifacts:

- `yolo26n-seg-fp16` (`b1`, `640x640`)
- `yolo26n-seg-fp16-b2-640x640` (`b2`, `640x640`)
- `yolo26x-seg-fp16-b1-1280x1280` (`b1`, `1280x1280`)

## Standalone scripts

The generation scripts live under `models/scripts/`:

| Script                       | Purpose                                                      |
| ---------------------------- | ------------------------------------------------------------ |
| `pin_yolo26_sources.py`      | Download and SHA-256 verify pinned YOLO26 checkpoints        |
| `generate_yolo26_models.py`  | Export checkpoints to OpenVINO IR with per-artifact metadata |
| `verify_yolo26_model_tree.py`| Validate artifact manifests and SHA-256 digests              |
| `yolo26_generation.py`       | Shared download, hashing, and spec helpers                   |

Pass the generated directory to `semantic_vision_ros` via `models_dir:=/path/to/models` or the
`SEMANTIC_VISION_MODELS_DIR` environment variable.
