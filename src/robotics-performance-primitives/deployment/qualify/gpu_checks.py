# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Numerical comparison helpers for bounded GPU tests, not production qualification."""

import numpy as np


def box_iou(first, second):
    """COCO xywh intersection-over-union."""
    ax, ay, aw, ah = first
    bx, by, bw, bh = second
    intersection = max(0.0, min(ax + aw, bx + bw) - max(ax, bx)) * max(
        0.0, min(ay + ah, by + bh) - max(ay, by)
    )
    union = aw * ah + bw * bh - intersection
    return intersection / union if union > 0 else 0.0


def compare_detections(cpu, gpu, threshold=0.25, minimum_iou=0.5):
    """Report matched detection agreement; no silent acceptance threshold."""
    left = [d for d in cpu if d["score"] >= threshold]
    right = [d for d in gpu if d["score"] >= threshold]
    unmatched = set(range(len(right)))
    matches = []
    for detection in sorted(left, key=lambda d: d["score"], reverse=True):
        candidates = [index for index in unmatched
                      if right[index]["image_id"] == detection["image_id"]
                      and right[index]["category_id"] == detection["category_id"]]
        if not candidates:
            continue
        index = max(candidates, key=lambda i: box_iou(detection["bbox"], right[i]["bbox"]))
        overlap = box_iou(detection["bbox"], right[index]["bbox"])
        if overlap >= minimum_iou:
            unmatched.remove(index)
            matches.append({"iou": overlap, "score_delta": abs(detection["score"] - right[index]["score"])})
    return {"confidence_threshold": threshold, "matching_iou_threshold": minimum_iou,
            "cpu_count": len(left), "gpu_count": len(right), "matched": len(matches),
            "unmatched_cpu": len(left) - len(matches), "unmatched_gpu": len(unmatched),
            "matches": matches, "accuracy_qualified": False,
            "comparison_has_evidence": bool(left and right)}


def latency_summary(seconds):
    """Separate first-request warmup from the small warm-inference sample."""
    values = np.asarray(seconds, dtype=float)
    if values.ndim != 1 or values.size < 1 or not np.isfinite(values).all() or (values < 0).any():
        raise ValueError("Expected nonnegative finite inference durations")
    warm = values[1:] * 1000
    return {
        "first_inference_ms": float(values[0] * 1000),
        "warm_samples": int(warm.size),
        "warm_p50_ms": float(np.percentile(warm, 50)) if warm.size else None,
        "warm_p95_ms": float(np.percentile(warm, 95)) if warm.size else None,
        "warm_max_ms": float(warm.max()) if warm.size else None,
        "sustained_performance_qualified": False,
    }


def numeric_difference(cpu, gpu):
    """Describe deviations while rejecting incomparable or invalid arrays."""
    cpu, gpu = np.asarray(cpu), np.asarray(gpu)
    if cpu.shape != gpu.shape or not np.isfinite(cpu).all() or not np.isfinite(gpu).all():
        raise ValueError("Expected finite arrays with matching shapes")
    difference = np.abs(cpu - gpu)
    return {"shape": list(cpu.shape), "max_absolute": float(difference.max()),
            "mean_absolute": float(difference.mean()),
            "rmse": float(np.sqrt(np.mean(np.square(cpu - gpu))))}
