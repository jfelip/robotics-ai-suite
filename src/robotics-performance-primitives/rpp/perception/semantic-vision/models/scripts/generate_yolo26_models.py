#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import argparse
import math
import os
from pathlib import Path
import shutil
import tempfile
import traceback

from yolo26_generation import (
    BATCHES,
    MODEL_SIZES,
    PINNED_VERSIONS,
    PRECISIONS,
    RESOLUTIONS,
    build_calibration_manifest,
    build_specs,
    image_files,
    load_sources,
    parse_selection,
    read_json,
    require_pinned_versions,
    sha256_file,
    utc_now,
    write_json_atomic,
)


GIB = 1024 * 1024 * 1024


def validate_topk_graph(operation_counts):
    broadcast_count = operation_counts.get("Broadcast", 0)
    tile_count = operation_counts.get("Tile", 0)
    gather_count = operation_counts.get("GatherElements", 0)
    if broadcast_count != 0 or tile_count != 3 or gather_count != 3:
        raise RuntimeError(
            "exported TopK graph is not the validated NPU-safe form: " +
            "Broadcast=" + str(broadcast_count) +
            ", Tile=" + str(tile_count) +
            ", GatherElements=" + str(gather_count))


def tensor_record(port):
    return {
        "names": sorted(port.get_names()),
        "type": port.get_element_type().get_type_name(),
        "shape": [int(value) for value in port.get_shape()],
    }


def inspect_model(xml_path, spec):
    import openvino as ov

    model = ov.Core().read_model(xml_path)
    inputs = [tensor_record(port) for port in model.inputs]
    outputs = [tensor_record(port) for port in model.outputs]
    expected_input = [
        spec["batch"], 3, spec["resolution"], spec["resolution"]]
    if len(inputs) != 1 or inputs[0]["shape"] != expected_input:
        raise RuntimeError(
            "exported model input does not match " + str(expected_input))

    if len(outputs) != 2:
        raise RuntimeError(
            "exported YOLO26 model must have exactly two outputs")
    output_shapes = [record["shape"] for record in outputs]
    detection = [spec["batch"], 300, 38]
    prototypes = [
        spec["batch"], 32,
        spec["resolution"] // 4, spec["resolution"] // 4]
    if detection not in output_shapes or prototypes not in output_shapes:
        raise RuntimeError(
            "exported YOLO26 output shapes are invalid: " + str(output_shapes))

    operation_counts = {}
    constant_types = {}
    for operation in model.get_ops():
        name = operation.get_type_name()
        operation_counts[name] = operation_counts.get(name, 0) + 1
        if name == "Constant":
            value_type = operation.get_output_element_type(0).get_type_name()
            constant_types[value_type] = constant_types.get(value_type, 0) + 1

    validate_topk_graph(operation_counts)
    precision = spec["precision"]
    if precision == "fp32" and constant_types.get("f32", 0) == 0:
        raise RuntimeError("FP32 export contains no FP32 constants")
    if precision == "fp16" and constant_types.get("f16", 0) == 0:
        raise RuntimeError("FP16 export contains no FP16 constants")
    if precision == "int8":
        quantized_constants = (
            constant_types.get("i8", 0) + constant_types.get("u8", 0))
        if (
            quantized_constants == 0 and operation_counts.get(
            "FakeQuantize", 0) == 0
        ):
            raise RuntimeError(
                "INT8 export contains no quantization graph evidence")

    return {
        "inputs": inputs,
        "outputs": outputs,
        "operation_counts": operation_counts,
        "constant_types": constant_types,
    }


def letterbox_rgb(path, resolution):
    import cv2
    import numpy

    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError("cannot decode calibration image: " + str(path))
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    source_height, source_width = rgb.shape[:2]
    scale = min(resolution / source_width, resolution / source_height)
    resized_width = min(
        resolution, max(1, int(math.floor(source_width * scale + 0.5))))
    resized_height = min(
        resolution, max(1, int(math.floor(source_height * scale + 0.5))))
    interpolation = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
    resized = cv2.resize(
        rgb, (resized_width, resized_height), interpolation=interpolation)
    output = numpy.full(
        (resolution, resolution, 3), 114, dtype=numpy.uint8)
    left = (resolution - resized_width) // 2
    top = (resolution - resized_height) // 2
    output[top:top + resized_height, left:left + resized_width] = resized
    return output.transpose(2, 0, 1).astype(numpy.float32) / 255.0


class CalibrationBatches:
    def __init__(self, paths, batch, resolution):
        self.paths = tuple(paths)
        self.batch = batch
        self.resolution = resolution

    def __len__(self):
        return (len(self.paths) + self.batch - 1) // self.batch

    def __getitem__(self, index):
        import numpy

        if index < 0 or index >= len(self):
            raise IndexError(index)
        images = []
        start = index * self.batch
        for offset in range(self.batch):
            path = self.paths[(start + offset) % len(self.paths)]
            images.append(letterbox_rgb(path, self.resolution))
        return numpy.stack(images)


def one_file(root, suffix):
    matches = sorted(Path(root).rglob("*" + suffix))
    if len(matches) != 1:
        raise RuntimeError(
            "expected one " + suffix + " file, found " + str(len(matches)))
    return matches[0]


def copy_float_export(spec, source_path, artifact_dir):
    from ultralytics import YOLO

    work_dir = artifact_dir.parent / "export-work"
    work_dir.mkdir()
    checkpoint = work_dir / source_path.name
    shutil.copy2(source_path, checkpoint)

    original_directory = Path.cwd()
    try:
        os.chdir(work_dir)
        model = YOLO(str(checkpoint))
        exported = Path(model.export(
            format="openvino",
            imgsz=spec["resolution"],
            batch=spec["batch"],
            dynamic=False,
            half=spec["precision"] == "fp16",
            int8=False,
            simplify=True,
        )).resolve()
    finally:
        os.chdir(original_directory)

    search_root = exported if exported.is_dir() else exported.parent
    source_xml = one_file(search_root, ".xml")
    source_bin = source_xml.with_suffix(".bin")
    if not source_bin.is_file():
        raise RuntimeError("OpenVINO BIN file is missing after export")
    artifact_dir.mkdir()
    shutil.copy2(source_xml, artifact_dir / (spec["file"] + ".xml"))
    shutil.copy2(source_bin, artifact_dir / (spec["file"] + ".bin"))
    metadata = source_xml.parent / "metadata.yaml"
    if metadata.is_file():
        shutil.copy2(metadata, artifact_dir / "metadata.yaml")


def quantize_int8(
    spec, source, versions, staging_dir,
    calibration_paths, subset_size, artifact_dir
):
    import nncf
    import openvino as ov

    fp16_spec = build_specs(
        (spec["size"],), ("fp16",),
        (spec["batch"],), (spec["resolution"],))[0]
    fp16_dir = staging_dir / fp16_spec["directory"]
    fp16_xml = fp16_dir / (spec["file"] + ".xml")
    if not verify_complete_artifact(
        fp16_dir, fp16_spec, source, versions
    ):
        raise FileNotFoundError(
            "INT8 requires a verified matching FP16 artifact: " +
            str(fp16_xml))

    model = ov.Core().read_model(fp16_xml)
    batches = CalibrationBatches(
        calibration_paths, spec["batch"], spec["resolution"])
    calibration = nncf.Dataset(batches)
    quantized = nncf.quantize(
        model,
        calibration,
        preset=nncf.QuantizationPreset.PERFORMANCE,
        subset_size=min(subset_size, len(batches)),
    )
    artifact_dir.mkdir()
    ov.save_model(
        quantized,
        artifact_dir / (spec["file"] + ".xml"),
        compress_to_fp16=False)


def append_metadata(path, spec, source, versions, calibration):
    if path.exists():
        text = path.read_text(encoding="utf-8").rstrip() + "\n"
    else:
        text = (
            "description: Pinned semantic_vision YOLO26 segmentation export\n"
            "author: Ultralytics\n"
            "date: '" + utc_now() + "'\n"
            "version: " + versions["ultralytics"] + "\n"
            "license: AGPL-3.0 License (https://ultralytics.com/license)\n"
            "task: segment\n"
            "batch: " + str(spec["batch"]) + "\n"
            "imgsz:\n"
            "- " + str(spec["resolution"]) + "\n"
            "- " + str(spec["resolution"]) + "\n"
        )
    text += (
        "semantic_vision_metadata_schema: 2\n"
        "semantic_vision_key: " + spec["key"] + "\n"
        "semantic_vision_source_sha256: " + source["sha256"] + "\n"
        "semantic_vision_precision: " + spec["precision"] + "\n"
        "semantic_vision_batch: " + str(spec["batch"]) + "\n"
        "semantic_vision_resolution: " + str(spec["resolution"]) + "\n"
        "semantic_vision_ultralytics: " + versions["ultralytics"] + "\n"
        "semantic_vision_openvino: " + versions["openvino"] + "\n"
        "semantic_vision_nncf: " + versions["nncf"] + "\n"
        "semantic_vision_calibration: " +
        (calibration["sha256"] if calibration else "none") + "\n"
        "NUM_CLASSES: 80\n"
        "DETECTION_SIZE: 38\n"
        "SEGMENTATION_CHANNELS: 32\n"
        "SEGMENTATION_SIZE: " + str(spec["resolution"] // 4) + "\n"
    )
    path.write_text(text, encoding="utf-8")


def file_record(path):
    return {
        "file": path.name,
        "bytes": path.stat().st_size,
        "sha256": sha256_file(path),
    }


def write_artifact_manifest(
    artifact_dir, spec, source, versions, inspection,
    calibration, calibration_subset, started_utc
):
    xml = artifact_dir / (spec["file"] + ".xml")
    binary = artifact_dir / (spec["file"] + ".bin")
    metadata = artifact_dir / "metadata.yaml"
    manifest = {
        "schema_version": 1,
        "status": "complete",
        "started_utc": started_utc,
        "created_utc": utc_now(),
        "identity": spec,
        "source": {
            key: source[key]
            for key in (
                "size", "model", "source", "license", "file",
                "path", "bytes", "sha256", "download_versions")
        },
        "versions": versions,
        "generation": {
            "format": "openvino",
            "dynamic": False,
            "simplify": True,
            "half": spec["precision"] == "fp16",
            "int8_method": (
                "NNCF PTQ from matching FP16 artifact"
                if spec["precision"] == "int8" else "none"),
            "calibration_subset_batches": (
                min(
                    calibration_subset,
                    (calibration["image_count"] + spec["batch"] - 1) //
                    spec["batch"])
                if calibration else 0),
        },
        "calibration": (
            {
                "sha256": calibration["sha256"],
                "image_count": calibration["image_count"],
                "root": calibration["root"],
                "source_manifest": calibration["source_manifest"],
            }
            if calibration else None),
        "inspection": inspection,
        "files": [
            file_record(xml),
            file_record(binary),
            file_record(metadata),
        ],
    }
    write_json_atomic(artifact_dir / "artifact_manifest.json", manifest)
    return manifest


def verify_complete_artifact(
    path, spec, source, versions, calibration=None
):
    manifest_path = path / "artifact_manifest.json"
    if not manifest_path.is_file():
        return False
    manifest = read_json(manifest_path)
    if (
        manifest.get("status") != "complete" or
        manifest.get("identity") != spec or
        manifest.get("source", {}).get("sha256") != source["sha256"] or
        manifest.get("source", {}).get("download_versions") !=
        source.get("download_versions") or
        manifest.get("versions") != versions
    ):
        return False
    if spec["precision"] == "int8":
        if (
            calibration is None or
            manifest.get("calibration", {}).get("sha256") !=
            calibration.get("sha256")
        ):
            return False
    for record in manifest.get("files", []):
        file_path = path / record.get("file", "")
        if (
            not file_path.is_file() or
            sha256_file(file_path) != record.get("sha256")
        ):
            return False
    return len(manifest.get("files", [])) == 3


def validate_int8_dependencies(specs, sources, versions, staging_dir):
    planned_fp16 = {
        (spec["size"], spec["batch"], spec["resolution"])
        for spec in specs
        if spec["precision"] == "fp16"
    }
    missing = []
    for spec in specs:
        if spec["precision"] != "int8":
            continue
        identity = (spec["size"], spec["batch"], spec["resolution"])
        if identity in planned_fp16:
            continue
        fp16_spec = build_specs(
            (spec["size"],), ("fp16",),
            (spec["batch"],), (spec["resolution"],))[0]
        fp16_dir = staging_dir / fp16_spec["directory"]
        if not verify_complete_artifact(
            fp16_dir, fp16_spec, sources[spec["size"]], versions
        ):
            missing.append(fp16_spec["key"])
    if missing:
        raise RuntimeError(
            "INT8 generation requires verified or planned FP16 artifacts: " +
            ", ".join(missing))


def promote_one(
    spec, source, versions, staging_dir,
    calibration, calibration_paths, subset_size, reserve_bytes, resume
):
    destination = staging_dir / spec["directory"]
    if destination.exists():
        if (
            resume and verify_complete_artifact(
                destination, spec, source, versions, calibration)
        ):
            print("skip verified artifact " + spec["key"])
            return "skipped"
        raise FileExistsError(
            "artifact exists; refusing overwrite: " + str(destination))

    temporary_root = Path(tempfile.mkdtemp(
        prefix="." + spec["key"] + ".", dir=staging_dir))
    artifact_dir = temporary_root / "artifact"
    started_utc = utc_now()
    try:
        if spec["precision"] == "int8":
            quantize_int8(
                spec, source, versions, staging_dir, calibration_paths,
                subset_size, artifact_dir)
        else:
            copy_float_export(spec, Path(source["path"]), artifact_dir)

        metadata = artifact_dir / "metadata.yaml"
        append_metadata(metadata, spec, source, versions, calibration)
        xml = artifact_dir / (spec["file"] + ".xml")
        inspection = inspect_model(xml, spec)
        write_artifact_manifest(
            artifact_dir, spec, source, versions, inspection,
            calibration, subset_size, started_utc)
        if shutil.disk_usage(staging_dir).free <= reserve_bytes:
            raise RuntimeError(
                "generated artifact would cross the free-space reserve")
        os.replace(artifact_dir, destination)
    finally:
        shutil.rmtree(temporary_root, ignore_errors=True)
    print("generated " + spec["key"])
    return "generated"


def write_failure(
    staging_dir, spec, source, versions, error, traceback_text
):
    failures = staging_dir / "_failures"
    failures.mkdir(exist_ok=True)
    stamp = utc_now().replace(":", "").replace("+00:00", "Z")
    write_json_atomic(
        failures / (spec["key"] + "-" + stamp + ".json"),
        {
            "schema_version": 1,
            "status": "failed",
            "failed_utc": utc_now(),
            "identity": spec,
            "source_sha256": source["sha256"],
            "versions": versions,
            "error": str(error),
            "traceback": traceback_text,
        })


def main():
    parser = argparse.ArgumentParser(
        description="Generate pinned static YOLO26 OpenVINO artifacts.")
    parser.add_argument("--sources-dir", required=True)
    parser.add_argument("--staging-dir", required=True)
    parser.add_argument("--sizes", default="n")
    parser.add_argument("--precisions", default="fp32,fp16,int8")
    parser.add_argument("--batches", default="1,2,3,4")
    parser.add_argument("--resolutions", default="320,640,1280")
    parser.add_argument("--calibration-dir")
    parser.add_argument("--calibration-subset", type=int, default=300)
    parser.add_argument("--reserve-gib", type=float, default=10.0)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--continue-on-error", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    try:
        sizes = parse_selection(args.sizes, MODEL_SIZES, "--sizes")
        precisions = parse_selection(
            args.precisions, PRECISIONS, "--precisions")
        batches = parse_selection(
            args.batches, BATCHES, "--batches", int)
        resolutions = parse_selection(
            args.resolutions, RESOLUTIONS, "--resolutions", int)
    except ValueError as error:
        parser.error(str(error))
    if args.calibration_subset <= 0 or args.reserve_gib < 0.0:
        parser.error("calibration subset must be positive and reserve nonnegative")
    if "int8" in precisions and not args.calibration_dir:
        parser.error("--calibration-dir is required for INT8 generation")

    sources_dir = Path(args.sources_dir).expanduser().resolve()
    staging_dir = Path(args.staging_dir).expanduser().resolve()
    _, sources = load_sources(sources_dir)
    missing = [size for size in sizes if size not in sources]
    if missing:
        parser.error("source manifest is missing sizes: " + ", ".join(missing))
    calibration = None
    calibration_paths = ()
    if args.calibration_dir:
        calibration = build_calibration_manifest(args.calibration_dir)
        calibration_paths = image_files(calibration["root"])
    if (
        "int8" in precisions and
        calibration is not None and
        calibration["source_manifest"] is None
    ):
        parser.error(
            "INT8 calibration directory must contain a pinned manifest.json")

    specs = build_specs(sizes, precisions, batches, resolutions)
    if args.dry_run:
        print("expected versions: " + str(PINNED_VERSIONS))
        if calibration:
            print(
                "calibration " + calibration["sha256"] +
                " images=" + str(calibration["image_count"]))
        for spec in specs:
            print(spec["key"] + " -> " + str(staging_dir / spec["directory"]))
        print("artifacts=" + str(len(specs)))
        return 0

    versions = require_pinned_versions()
    staging_dir.mkdir(parents=True, exist_ok=True)
    validate_int8_dependencies(specs, sources, versions, staging_dir)
    plan = {
        "schema_version": 1,
        "created_utc": utc_now(),
        "sources_dir": str(sources_dir),
        "staging_dir": str(staging_dir),
        "versions": versions,
        "calibration": calibration,
        "calibration_subset": args.calibration_subset,
        "reserve_bytes": int(args.reserve_gib * GIB),
        "specs": specs,
    }
    manifests_dir = staging_dir / "_manifests"
    manifests_dir.mkdir(exist_ok=True)
    write_json_atomic(manifests_dir / "generation_plan.json", plan)

    failures = 0
    reserve_bytes = int(args.reserve_gib * GIB)
    for spec in specs:
        if shutil.disk_usage(staging_dir).free <= reserve_bytes:
            raise RuntimeError("free-space reserve would be crossed")
        try:
            promote_one(
                spec, sources[spec["size"]], versions, staging_dir,
                calibration if spec["precision"] == "int8" else None,
                calibration_paths, args.calibration_subset,
                reserve_bytes, args.resume)
        except Exception as error:
            failures += 1
            write_failure(
                staging_dir, spec, sources[spec["size"]], versions,
                error, traceback.format_exc())
            print("failed " + spec["key"] + ": " + str(error))
            if not args.continue_on_error:
                return 1
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
