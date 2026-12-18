#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import ssl
import subprocess
import time
import urllib.error
import urllib.parse
import urllib.request


MODEL_SIZES = ("n", "s", "m", "l", "x")
PRECISIONS = ("fp32", "fp16", "int8")
BATCHES = (1, 2, 3, 4)
RESOLUTIONS = (320, 640, 1280)
IMAGE_SUFFIXES = (".bmp", ".jpeg", ".jpg", ".png")
DOWNLOAD_ATTEMPTS = 5
DOWNLOAD_TIMEOUT_SECONDS = 60
CURL_CONNECT_TIMEOUT_SECONDS = 30
CURL_MAX_TIME_SECONDS = 900
CURL_RETRIES = 4

PINNED_VERSIONS = {
    "ultralytics": "8.4.9",
    "openvino": "2026.1.0-21367-63e31528c62-releases/2026/1",
    "nncf": "3.3.0",
    "torch": "2.13.0+cu130",
    "torchvision": "0.28.0+cu130",
}
# Export runs on the CPU, so the CPU build of the same release is equivalent.
ACCEPTED_LOCAL_BUILDS = {
    "torch": ("cu130", "cpu"),
    "torchvision": ("cu130", "cpu"),
}


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        while True:
            block = stream.read(1024 * 1024)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


class DownloadError(RuntimeError):
    def __init__(self, message, errors):
        super().__init__(message)
        self.errors = tuple(errors)


def is_tls_verification_error(error):
    pending = [error]
    visited = set()
    while pending:
        current = pending.pop()
        if id(current) in visited:
            continue
        visited.add(id(current))
        if isinstance(current, ssl.SSLCertVerificationError):
            return True
        reason = getattr(current, "reason", None)
        cause = getattr(current, "__cause__", None)
        context = getattr(current, "__context__", None)
        for nested in (reason, cause, context):
            if isinstance(nested, BaseException):
                pending.append(nested)
    return False


def verify_download(output, expected_sha256, expected_bytes):
    observed_bytes = output.stat().st_size
    if observed_bytes != expected_bytes:
        raise OSError(
            "byte count mismatch: expected " + str(expected_bytes) +
            ", found " + str(observed_bytes))
    observed_sha256 = sha256_file(output)
    if observed_sha256 != expected_sha256:
        raise ValueError(
            "SHA-256 mismatch: expected " + expected_sha256 +
            ", found " + observed_sha256)


def download_with_curl(
    url, output, timeout, runner,
    connect_timeout=CURL_CONNECT_TIMEOUT_SECONDS,
    max_time=CURL_MAX_TIME_SECONDS,
):
    command = [
        "curl",
        "--fail",
        "--location",
        "--proto", "=https",
        "--proto-redir", "=https",
        "--retry", str(CURL_RETRIES),
        "--retry-all-errors",
        "--retry-max-time", str(max_time),
        "--connect-timeout", str(min(timeout, connect_timeout)),
        "--max-time", str(max_time),
        "--user-agent", "semantic-vision-pinner/1",
    ]
    if output.is_file() and output.stat().st_size > 0:
        command.extend(["--continue-at", "-"])
    command.extend(["--output", str(output), url])
    completed = runner(
        command, text=True, capture_output=True, check=False)
    if completed.returncode != 0:
        detail = completed.stderr.strip()
        raise OSError(
            "curl exited with status " + str(completed.returncode) +
            (": " + detail if detail else ""))


def download_verified(
    url, output, expected_sha256, expected_bytes,
    attempts=DOWNLOAD_ATTEMPTS, timeout=DOWNLOAD_TIMEOUT_SECONDS,
    opener=urllib.request.urlopen, sleeper=time.sleep, allowed_http_url=None,
    curl_runner=subprocess.run,
):
    if attempts < DOWNLOAD_ATTEMPTS:
        raise ValueError(
            "download attempts must be at least " + str(DOWNLOAD_ATTEMPTS))
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme not in ("https", "file"):
        if parsed.scheme != "http" or url != allowed_http_url:
            raise ValueError("download URL must use HTTPS or file")
    output = Path(output)
    if output.is_file():
        size = output.stat().st_size
        if (
            size == expected_bytes and
            sha256_file(output) == expected_sha256
        ):
            print("reuse verified download: " + str(output))
            return
        if size >= expected_bytes:
            print(
                "warning: resetting corrupt download target before retry: " +
                str(output) + " bytes=" + str(size))
            output.write_bytes(b"")

    errors = []
    for attempt in range(1, attempts + 1):
        offset = output.stat().st_size if output.is_file() else 0
        headers = {"User-Agent": "semantic-vision-pinner/1"}
        if offset:
            headers["Range"] = "bytes=" + str(offset) + "-"
        request = urllib.request.Request(url, headers=headers)
        try:
            with opener(request, timeout=timeout) as source:
                status = source.getcode()
                append = offset > 0 and status == 206
                if append:
                    content_range = source.headers.get("Content-Range", "")
                    if not content_range.startswith(
                        "bytes " + str(offset) + "-"
                    ):
                        raise OSError(
                            "server returned an invalid Content-Range: " +
                            content_range)
                mode = "ab" if append else "wb"
                with output.open(mode) as destination:
                    shutil.copyfileobj(source, destination, 1024 * 1024)
            verify_download(output, expected_sha256, expected_bytes)
            return
        except ValueError:
            raise
        except (OSError, urllib.error.URLError) as error:
            errors.append(error)
            retained = output.stat().st_size if output.is_file() else 0
            print(
                "download attempt " + str(attempt) + "/" + str(attempts) +
                " failed for " + url + ": " + repr(error) +
                "; retained_bytes=" + str(retained))
            if attempt < attempts:
                delay = 2 ** (attempt - 1)
                print("retrying in " + str(delay) + " seconds")
                sleeper(delay)
    if (
        parsed.scheme == "https" and
        errors and
        not any(is_tls_verification_error(error) for error in errors)
    ):
        if output.is_file() and output.stat().st_size >= expected_bytes:
            output.write_bytes(b"")
        print(
            "urllib attempts exhausted; retrying verified HTTPS download "
            "with system curl")
        try:
            download_with_curl(url, output, timeout, curl_runner)
            verify_download(output, expected_sha256, expected_bytes)
            return
        except ValueError:
            raise
        except OSError as error:
            errors.append(error)
    raise DownloadError(
        "download failed after " + str(attempts) +
        " attempts with urllib for " + url + ": " + repr(errors[-1]),
        errors)


def write_json_atomic(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp-" + str(os.getpid()))
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write("\n")
    os.replace(temporary, path)


def read_json(path):
    with Path(path).open("r", encoding="utf-8") as stream:
        return json.load(stream)


def parse_selection(text, allowed, name, convert=str):
    values = []
    for token in text.split(","):
        token = token.strip()
        if token:
            values.append(convert(token))
    unknown = set(values) - set(allowed)
    if not values or unknown:
        choices = ", ".join(str(value) for value in allowed)
        raise ValueError(name + " must contain only: " + choices)
    return tuple(value for value in allowed if value in values)


def model_key(size, precision, batch, resolution):
    return (
        "yolo26" + size + "-seg-" + precision +
        "-b" + str(batch) + "-" +
        str(resolution) + "x" + str(resolution)
    )


def artifact_directory(size, precision, batch, resolution):
    base = "yolo26" + size + "-seg-" + precision
    if batch == 1 and resolution == 640:
        return base
    return model_key(size, precision, batch, resolution)


def model_file(size):
    return "yolo26" + size + "-seg"


def build_specs(sizes, precisions, batches, resolutions):
    specs = []
    for size in sizes:
        for precision in precisions:
            for batch in batches:
                for resolution in resolutions:
                    specs.append({
                        "size": size,
                        "precision": precision,
                        "batch": batch,
                        "resolution": resolution,
                        "key": model_key(
                            size, precision, batch, resolution),
                        "directory": artifact_directory(
                            size, precision, batch, resolution),
                        "file": model_file(size),
                    })
    return specs


def installed_versions():
    import nncf
    import openvino
    import torch
    import torchvision
    import ultralytics

    return {
        "ultralytics": ultralytics.__version__,
        "openvino": openvino.__version__,
        "nncf": nncf.__version__,
        "torch": torch.__version__,
        "torchvision": torchvision.__version__,
    }


def version_matches(name, expected, actual):
    if actual == expected:
        return True
    builds = ACCEPTED_LOCAL_BUILDS.get(name)
    if builds is None or not isinstance(actual, str):
        return False
    release, _, build = actual.partition("+")
    return release == expected.partition("+")[0] and build in builds


def require_pinned_versions():
    actual = installed_versions()
    mismatches = []
    for name, expected in PINNED_VERSIONS.items():
        if not version_matches(name, expected, actual.get(name)):
            mismatches.append(
                name + ": expected " + expected +
                ", found " + str(actual.get(name)))
    if mismatches:
        raise RuntimeError(
            "generation environment is not pinned: " + "; ".join(mismatches))
    return actual


def source_manifest_path(sources_dir):
    return Path(sources_dir) / "sources.json"


def load_sources(sources_dir):
    manifest_path = source_manifest_path(sources_dir)
    manifest = read_json(manifest_path)
    if manifest.get("schema_version") not in (1, 2):
        raise ValueError("unsupported source manifest schema")
    legacy_versions = manifest.get("pinned_versions")

    records = {}
    for record in manifest.get("sources", []):
        size = record.get("size")
        if size in records:
            raise ValueError("duplicate source size in manifest: " + str(size))
        path = Path(sources_dir) / record.get("file", "")
        if not path.is_file():
            raise FileNotFoundError("source checkpoint is missing: " + str(path))
        observed_hash = sha256_file(path)
        if observed_hash != record.get("sha256"):
            raise ValueError("source checkpoint hash mismatch: " + str(path))
        download_versions = record.get("download_versions", legacy_versions)
        if not isinstance(download_versions, dict):
            raise ValueError("source record has no download toolchain")
        records[size] = dict(
            record,
            path=str(path.resolve()),
            download_versions=download_versions)
    return manifest, records


def image_files(calibration_dir):
    root = Path(calibration_dir)
    if not root.is_dir():
        raise FileNotFoundError(
            "calibration directory is missing: " + str(root))
    paths = [
        path for path in root.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    ]
    paths.sort(key=lambda path: path.relative_to(root).as_posix())
    if not paths:
        raise ValueError("calibration directory contains no supported images")
    return paths


def build_calibration_manifest(calibration_dir):
    root = Path(calibration_dir).resolve()
    records = []
    combined = hashlib.sha256()
    for path in image_files(root):
        relative = path.relative_to(root).as_posix()
        file_hash = sha256_file(path)
        records.append({
            "path": relative,
            "bytes": path.stat().st_size,
            "sha256": file_hash,
        })
        combined.update(relative.encode("utf-8"))
        combined.update(b"\0")
        combined.update(file_hash.encode("ascii"))
        combined.update(b"\0")
    source_manifest = None
    source_path = root / "manifest.json"
    if source_path.is_file():
        source = read_json(source_path)
        if (
            source.get("status") != "complete" or
            source.get("image_count") != len(records)
        ):
            raise ValueError("calibration source manifest is incomplete")
        expected = {
            record.get("file"): (
                record.get("bytes"), record.get("sha256"))
            for record in source.get("images", [])
        }
        observed = {
            record["path"]: (record["bytes"], record["sha256"])
            for record in records
        }
        if expected != observed:
            raise ValueError(
                "calibration images do not match their pinned manifest")
        source_manifest = {
            "file": source_path.name,
            "sha256": sha256_file(source_path),
        }
        for key in (
            "dataset", "license_url", "archive_url", "archive_transport_url",
            "archive_transport_authenticated", "archive_bytes",
            "archive_sha256",
            "selection_algorithm", "selection_seed", "frame_set_id",
            "frame_set_sha256",
        ):
            if key in source:
                source_manifest[key] = source[key]

    return {
        "schema_version": 1,
        "root": str(root),
        "image_count": len(records),
        "sha256": combined.hexdigest(),
        "source_manifest": source_manifest,
        "images": records,
    }

