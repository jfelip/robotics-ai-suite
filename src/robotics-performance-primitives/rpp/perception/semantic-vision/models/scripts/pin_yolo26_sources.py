#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import urllib.parse

from yolo26_generation import (
    MODEL_SIZES,
    PINNED_VERSIONS,
    download_verified,
    parse_selection,
    read_json,
    require_pinned_versions,
    sha256_file,
    source_manifest_path,
    utc_now,
    write_json_atomic,
)


def parse_source(text):
    if "=" not in text:
        raise ValueError("--source must use SIZE=PATH_OR_MODEL_ID")
    size, value = text.split("=", 1)
    size = size.strip()
    value = value.strip()
    if size not in MODEL_SIZES or not value:
        raise ValueError(
            "--source size must be one of: " + ", ".join(MODEL_SIZES))
    return size, value


def load_source_lock(path):
    lock = json.loads(Path(path).read_text(encoding="utf-8"))
    if lock.get("schema_version") != 1:
        raise ValueError("unsupported source lock schema")
    license_name = lock.get("license")
    if not isinstance(license_name, str) or not license_name:
        raise ValueError("source lock must declare a license")
    if lock.get("toolchain") != PINNED_VERSIONS:
        raise ValueError("source lock toolchain does not match pinned versions")
    records = {}
    for record in lock.get("sources", []):
        size = record.get("size")
        identifier = record.get("identifier")
        url = record.get("url")
        expected_hash = record.get("sha256")
        expected_bytes = record.get("bytes")
        if size not in MODEL_SIZES or size in records:
            raise ValueError("source lock has invalid or duplicate size")
        if not isinstance(identifier, str) or not identifier:
            raise ValueError("source lock identifier is missing")
        if not isinstance(url, str):
            raise ValueError("source lock URL is missing")
        parsed_url = urllib.parse.urlparse(url)
        if (
            parsed_url.scheme != "https" or
            Path(parsed_url.path).name != identifier
        ):
            raise ValueError("source lock URL must be HTTPS and match identifier")
        if not isinstance(expected_hash, str) or not re.fullmatch(
                r"[0-9a-f]{64}", expected_hash):
            raise ValueError("source lock SHA-256 is invalid")
        if not isinstance(expected_bytes, int) or expected_bytes <= 0:
            raise ValueError("source lock byte count is invalid")
        records[size] = {
            "source": url,
            "identifier": identifier,
            "license": license_name,
            "expected_sha256": expected_hash,
            "expected_bytes": expected_bytes,
        }
    if set(records) != set(MODEL_SIZES):
        raise ValueError("source lock must contain every model size")
    return records


def existing_records(sources_dir):
    path = source_manifest_path(sources_dir)
    if not path.exists():
        return {}
    manifest = read_json(path)
    if manifest.get("schema_version") not in (1, 2):
        raise ValueError("unsupported source manifest schema")
    legacy_versions = manifest.get("pinned_versions")
    records = {}
    for original in manifest.get("sources", []):
        record = dict(original)
        if "download_versions" not in record:
            if not isinstance(legacy_versions, dict):
                raise ValueError("source record has no download toolchain")
            record["download_versions"] = legacy_versions
        records[record["size"]] = record
    return records


def write_manifest(sources_dir, records, versions):
    manifest = {
        "schema_version": 2,
        "updated_utc": utc_now(),
        "manifest_writer_versions": versions,
        "sources": [records[size] for size in MODEL_SIZES if size in records],
    }
    write_json_atomic(source_manifest_path(sources_dir), manifest)


def download_checkpoint(
    identifier, output, expected_sha256=None, expected_bytes=None
):
    if urllib.parse.urlparse(identifier).scheme == "https":
        if expected_sha256 is None or expected_bytes is None:
            raise ValueError(
                "direct HTTPS checkpoints require expected SHA-256 and bytes")
        download_verified(
            identifier, output, expected_sha256, expected_bytes)
        return
    from ultralytics import YOLO

    with tempfile.TemporaryDirectory(prefix="yolo26-source-") as directory:
        original_directory = Path.cwd()
        try:
            os.chdir(directory)
            model = YOLO(identifier)
            checkpoint = Path(model.ckpt_path).resolve()
            if not checkpoint.is_file():
                raise RuntimeError(
                    "Ultralytics did not resolve a checkpoint: " + identifier)
            shutil.copy2(checkpoint, output)
        finally:
            os.chdir(original_directory)


def pin_one(
        sources_dir, size, source, license_name, records, versions, resume,
        expected_sha256=None, expected_bytes=None):
    target = sources_dir / ("yolo26" + size + "-seg.pt")
    previous = records.get(size)
    if target.exists():
        current_hash = sha256_file(target)
        source_matches = (
            previous and previous.get("source") == source
        ) or (
            expected_sha256 is not None and current_hash == expected_sha256
        )
        if (
            resume and previous and
            source_matches and
            previous.get("license") == license_name and
            previous.get("sha256") == current_hash and
            (expected_sha256 is None or
             current_hash == expected_sha256) and
            (expected_bytes is None or target.stat().st_size == expected_bytes)
        ):
            previous["source"] = source
            if expected_sha256 is not None:
                previous["expected_sha256"] = expected_sha256
            if expected_bytes is not None:
                previous["expected_bytes"] = expected_bytes
            write_manifest(sources_dir, records, versions)
            print("skip verified source " + size + ": " + str(target))
            return
        raise FileExistsError(
            "source target already exists; refusing overwrite: " + str(target))

    source_path = Path(source).expanduser()
    temporary = target.with_name(target.name + ".download")
    if source_path.is_file():
        shutil.copy2(source_path.resolve(), temporary)
    else:
        download_checkpoint(
            source, temporary, expected_sha256, expected_bytes)
    file_hash = sha256_file(temporary)
    if expected_sha256 is not None and file_hash != expected_sha256:
        raise ValueError(
            "checkpoint SHA-256 mismatch for " + size +
            ": expected " + expected_sha256 + ", found " + file_hash)
    if (
        expected_bytes is not None and
        temporary.stat().st_size != expected_bytes
    ):
        raise ValueError(
            "checkpoint byte count mismatch for " + size +
            ": expected " + str(expected_bytes) +
            ", found " + str(temporary.stat().st_size))
    os.replace(temporary, target)

    records[size] = {
        "size": size,
        "model": "yolo26" + size + "-seg",
        "source": source,
        "license": license_name,
        "file": target.name,
        "bytes": target.stat().st_size,
        "sha256": file_hash,
        "pinned_utc": utc_now(),
        "download_versions": versions,
    }
    if expected_sha256 is not None:
        records[size]["expected_sha256"] = expected_sha256
    if expected_bytes is not None:
        records[size]["expected_bytes"] = expected_bytes
    write_manifest(sources_dir, records, versions)
    print("pinned source " + size + ": " + str(target))


def main():
    parser = argparse.ArgumentParser(
        description="Pin explicit YOLO26 checkpoints and write sources.json.")
    parser.add_argument("--sources-dir", required=True)
    source_group = parser.add_mutually_exclusive_group(required=True)
    source_group.add_argument(
        "--source", action="append",
        help="SIZE=PATH_OR_MODEL_ID; repeat for each requested size")
    source_group.add_argument(
        "--lock",
        help="credential-free source lock with identifiers and expected hashes")
    parser.add_argument("--license", default="AGPL-3.0")
    parser.add_argument(
        "--sizes", default="n,s,m,l,x",
        help="comma-separated checkpoint sizes to acquire")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    requested = {}
    try:
        sizes = parse_selection(args.sizes, MODEL_SIZES, "--sizes")
        if args.lock:
            locked = load_source_lock(args.lock)
            requested = {size: locked[size] for size in sizes}
        else:
            for text in args.source:
                size, source = parse_source(text)
                if size in requested:
                    raise ValueError("duplicate --source size: " + size)
                requested[size] = {
                    "source": source,
                    "license": args.license,
                    "expected_sha256": None,
                    "expected_bytes": None,
                }
            if set(requested) != set(sizes):
                raise ValueError(
                    "--sizes must exactly match the explicit --source sizes")
    except ValueError as error:
        parser.error(str(error))

    sources_dir = Path(args.sources_dir).expanduser().resolve()
    if args.dry_run:
        for size in MODEL_SIZES:
            if size in requested:
                print(
                    size + " " + requested[size]["source"] + " -> " +
                    str(sources_dir / ("yolo26" + size + "-seg.pt")))
        print("expected versions: " + str(PINNED_VERSIONS))
        return 0

    versions = require_pinned_versions()
    sources_dir.mkdir(parents=True, exist_ok=True)
    records = existing_records(sources_dir)
    for size in MODEL_SIZES:
        if size in requested:
            pin_one(
                sources_dir, size, requested[size]["source"],
                requested[size]["license"], records, versions, args.resume,
                requested[size]["expected_sha256"],
                requested[size]["expected_bytes"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
