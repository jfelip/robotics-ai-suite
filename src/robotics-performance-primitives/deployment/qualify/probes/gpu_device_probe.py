# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Assert explicit OpenVINO GPU compilation or expected device denial."""

import argparse
import json
from pathlib import Path

import numpy as np
import openvino as ov
from openvino import opset13 as ops


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--expect-unavailable", action="store_true")
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    core = ov.Core()
    data = ops.parameter([1, 8], np.float32)
    model = ov.Model([ops.add(data, ops.constant(np.ones((1, 8), np.float32)))], [data])
    report = {"openvino": ov.__version__, "available_devices": core.available_devices}
    try:
        compiled = core.compile_model(model, "GPU", {"PERFORMANCE_HINT": "LATENCY"})
    except RuntimeError as error:
        if not args.expect_unavailable:
            raise
        report.update(expected_gpu_rejection=True, error=str(error))
    else:
        if args.expect_unavailable:
            raise AssertionError("GPU unexpectedly usable without render-device exposure")
        actual = list(compiled.get_property("EXECUTION_DEVICES"))
        assert actual and all(device.split(".")[0] == "GPU" for device in actual), actual
        result = list(compiled([np.zeros((1, 8), np.float32)]).values())[0]
        np.testing.assert_array_equal(result, np.ones((1, 8), np.float32))
        report.update(execution_devices=actual, gpu_name=core.get_property("GPU", "FULL_DEVICE_NAME"))
    args.report.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()
