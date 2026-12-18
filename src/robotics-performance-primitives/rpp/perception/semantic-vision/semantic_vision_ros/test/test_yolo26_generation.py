#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for YOLO26 model pinning, generation, and verification scripts."""

import hashlib
import io
import json
from pathlib import Path
import ssl
import subprocess
import sys
import tempfile
import unittest
import urllib.error


COMPONENT_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = COMPONENT_ROOT / 'models' / 'scripts'
sys.path.insert(0, str(SCRIPTS))

from generate_yolo26_models import (  # noqa: E402
    append_metadata,
    file_record,
    promote_one,
    validate_int8_dependencies,
    validate_topk_graph,
    verify_complete_artifact,
)
from pin_yolo26_sources import load_source_lock, pin_one  # noqa: E402
from verify_yolo26_model_tree import (  # noqa: E402
    required_specs,
    verify_artifact,
)
from yolo26_generation import (  # noqa: E402
    build_calibration_manifest,
    build_specs,
    download_verified,
    DownloadError,
    PINNED_VERSIONS,
    sha256_file,
    version_matches,
    write_json_atomic,
)


class Yolo26GenerationTest(unittest.TestCase):
    """Tests covering pinned source verification and model tree integrity."""

    class Response(io.BytesIO):
        """In-memory urllib response stub."""

        def __init__(self, data, status=200, headers=None):
            """Initialize the stub response payload and metadata."""
            super().__init__(data)
            self.status = status
            self.headers = headers or {}

        def getcode(self):
            """Return the HTTP status code."""
            return self.status

    def test_committed_source_lock_is_complete_and_pinned(self):
        """Ensure the committed YOLO26 source lock covers all five model sizes."""
        records = load_source_lock(
            COMPONENT_ROOT / 'models' / 'yolo26_sources.lock.json')

        self.assertEqual(set(records), {'n', 's', 'm', 'l', 'x'})
        for record in records.values():
            self.assertTrue(record['source'].endswith('-seg.pt'))
            self.assertTrue(record['source'].startswith('https://'))
            self.assertEqual(len(record['expected_sha256']), 64)
            self.assertGreater(record['expected_bytes'], 0)

    def test_accepts_cpu_build_of_pinned_torch_release_only(self):
        torch = PINNED_VERSIONS['torch']
        self.assertTrue(version_matches('torch', torch, torch))
        self.assertTrue(version_matches('torch', torch, '2.13.0+cpu'))
        self.assertFalse(version_matches('torch', torch, '2.13.1+cpu'))
        self.assertFalse(version_matches('torch', torch, '2.13.0+rocm6'))
        self.assertFalse(version_matches('torch', torch, None))
        self.assertTrue(version_matches('torchvision', '0.28.0+cu130', '0.28.0+cpu'))
        self.assertFalse(version_matches('ultralytics', '8.4.9', '8.4.9+cpu'))

    def test_builds_unique_nano_cross(self):
        specs = build_specs(
            ('n',), ('fp32', 'fp16', 'int8'),
            (1, 2, 3, 4), (320, 640, 1280))

        self.assertEqual(len(specs), 36)
        self.assertEqual(len({spec['key'] for spec in specs}), 36)
        baseline = [
            spec for spec in specs
            if spec['precision'] == 'fp16' and
            spec['batch'] == 1 and spec['resolution'] == 640
        ][0]
        self.assertEqual(baseline['directory'], 'yolo26n-seg-fp16')

    def test_verifier_profiles_define_runtime_and_full_matrix(self):
        runtime = required_specs('runtime_ready')
        full = required_specs('full_matrix')

        self.assertEqual(
            [spec['key'] for spec in runtime],
            [
                'yolo26n-seg-fp16-b1-640x640',
                'yolo26n-seg-fp16-b2-640x640',
                'yolo26x-seg-fp16-b1-1280x1280',
            ])
        self.assertEqual(len(full), 17)
        self.assertEqual(required_specs('ready_to_run'), full)

    def test_locked_source_dry_run_can_select_runtime_sizes(self):
        """Ensure dry-run source pinning respects the selected model sizes."""
        with tempfile.TemporaryDirectory() as directory:
            completed = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS / 'pin_yolo26_sources.py'),
                    '--sources-dir', str(Path(directory) / 'sources'),
                    '--lock',
                    str(COMPONENT_ROOT / 'models' / 'yolo26_sources.lock.json'),
                    '--sizes', 'n,x',
                    '--resume',
                    '--dry-run',
                ],
                text=True,
                capture_output=True,
                check=False,
            )

        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn('yolo26n-seg.pt', completed.stdout)
        self.assertIn('yolo26x-seg.pt', completed.stdout)
        self.assertNotIn('yolo26s-seg.pt', completed.stdout)

    def test_download_retries_are_exponential_and_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            calls = []
            sleeps = []

            def failing_opener(request, timeout):
                calls.append((request.full_url, timeout))
                raise urllib.error.URLError('connection reset')

            with self.assertRaisesRegex(
                DownloadError, 'failed after 5 attempts'
            ):
                download_verified(
                    'https://example.invalid/asset', output,
                    sha256_file(__file__), Path(__file__).stat().st_size,
                    opener=failing_opener, sleeper=sleeps.append,
                    curl_runner=lambda command, **kwargs:
                        subprocess.CompletedProcess(command, 22, '', 'failed'))

            self.assertEqual(len(calls), 5)
            self.assertEqual(sleeps, [1, 2, 4, 8])

    def test_download_uses_bounded_verified_curl_fallback(self):
        payload = b'verified curl payload'
        offset = 8
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            output.write_bytes(payload[:offset])
            commands = []

            def failing_opener(request, timeout):
                raise ConnectionResetError('connection reset')

            def successful_curl(command, **kwargs):
                commands.append((command, kwargs))
                with output.open('ab') as stream:
                    stream.write(payload[offset:])
                return subprocess.CompletedProcess(command, 0, '', '')

            download_verified(
                'https://example.invalid/asset', output,
                hashlib.sha256(payload).hexdigest(), len(payload),
                opener=failing_opener, sleeper=lambda delay: None,
                curl_runner=successful_curl)

            self.assertEqual(output.read_bytes(), payload)
            self.assertEqual(len(commands), 1)
            command, kwargs = commands[0]
            self.assertIsInstance(command, list)
            self.assertIn('--fail', command)
            self.assertIn('--location', command)
            self.assertEqual(command[command.index('--proto') + 1], '=https')
            self.assertEqual(
                command[command.index('--proto-redir') + 1], '=https')
            self.assertIn('--retry', command)
            self.assertIn('--retry-max-time', command)
            self.assertIn('--connect-timeout', command)
            self.assertIn('--max-time', command)
            self.assertIn('--continue-at', command)
            self.assertNotIn('-k', command)
            self.assertNotIn('--insecure', command)
            self.assertEqual(command[-1], 'https://example.invalid/asset')
            self.assertEqual(
                kwargs,
                {'text': True, 'capture_output': True, 'check': False})

    def test_download_reports_curl_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            curl_calls = []

            def failing_opener(request, timeout):
                raise ConnectionResetError('connection reset')

            def failing_curl(command, **kwargs):
                curl_calls.append(command)
                return subprocess.CompletedProcess(
                    command, 28, '', 'operation timed out')

            with self.assertRaisesRegex(DownloadError, 'curl exited'):
                download_verified(
                    'https://example.invalid/asset', output,
                    '0' * 64, 1, opener=failing_opener,
                    sleeper=lambda delay: None, curl_runner=failing_curl)
            self.assertEqual(len(curl_calls), 1)

    def test_download_rejects_corrupt_curl_output(self):
        payload = b'corrupt curl output'
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'

            def failing_opener(request, timeout):
                raise ConnectionResetError('connection reset')

            def corrupt_curl(command, **kwargs):
                output.write_bytes(payload)
                return subprocess.CompletedProcess(command, 0, '', '')

            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                download_verified(
                    'https://example.invalid/asset', output,
                    '0' * 64, len(payload), opener=failing_opener,
                    sleeper=lambda delay: None, curl_runner=corrupt_curl)
            self.assertEqual(output.read_bytes(), payload)

    def test_tls_failure_never_invokes_curl(self):
        tls_error = ssl.SSLCertVerificationError(1, 'hostname mismatch')
        curl_calls = []

        def failing_opener(request, timeout):
            raise urllib.error.URLError(tls_error)

        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(DownloadError):
                download_verified(
                    'https://example.invalid/asset',
                    Path(directory) / 'asset.download',
                    '0' * 64, 1, opener=failing_opener,
                    sleeper=lambda delay: None,
                    curl_runner=lambda command, **kwargs:
                        curl_calls.append(command))
        self.assertEqual(curl_calls, [])

    def test_urllib_success_never_invokes_curl(self):
        payload = b'urllib payload'
        curl_calls = []
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            download_verified(
                'https://example.invalid/asset', output,
                hashlib.sha256(payload).hexdigest(), len(payload),
                opener=lambda request, timeout: self.Response(payload),
                sleeper=lambda delay: None,
                curl_runner=lambda command, **kwargs:
                    curl_calls.append(command))
            self.assertEqual(output.read_bytes(), payload)
        self.assertEqual(curl_calls, [])

    def test_download_rejects_hash_mismatch(self):
        payload = b'wrong payload'
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'

            def opener(request, timeout):
                return self.Response(payload)

            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                download_verified(
                    'https://example.invalid/asset', output,
                    '0' * 64, len(payload), opener=opener,
                    sleeper=lambda delay: None)
            self.assertEqual(output.read_bytes(), payload)

    def test_download_recovers_corrupt_complete_target_once(self):
        payload = b'verified payload'
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            output.write_bytes(b'x' * len(payload))
            requests = []

            def opener(request, timeout):
                requests.append(request)
                return self.Response(payload)

            download_verified(
                'https://example.invalid/asset', output,
                hashlib.sha256(payload).hexdigest(), len(payload),
                opener=opener, sleeper=lambda delay: None)

            self.assertEqual(output.read_bytes(), payload)
            self.assertEqual(len(requests), 1)
            self.assertIsNone(requests[0].get_header('Range'))

    def test_download_resumes_partial_target(self):
        payload = b'resumable payload'
        offset = 6
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'asset.download'
            output.write_bytes(payload[:offset])
            requests = []

            def opener(request, timeout):
                requests.append(request)
                return self.Response(
                    payload[offset:], status=206,
                    headers={
                        'Content-Range':
                            'bytes ' + str(offset) + '-' +
                            str(len(payload) - 1) + '/' + str(len(payload)),
                    })

            download_verified(
                'https://example.invalid/asset', output,
                hashlib.sha256(payload).hexdigest(), len(payload),
                opener=opener, sleeper=lambda delay: None)

            self.assertEqual(output.read_bytes(), payload)
            self.assertEqual(
                requests[0].get_header('Range'),
                'bytes=' + str(offset) + '-')

    def test_download_rejects_plain_http(self):
        """Ensure unencrypted HTTP downloads are rejected by default."""
        with tempfile.TemporaryDirectory() as directory:
            curl_calls = []
            with self.assertRaisesRegex(ValueError, 'must use HTTPS'):
                download_verified(
                    'http://example.invalid/asset',
                    Path(directory) / 'asset.download',
                    '0' * 64, 1,
                    curl_runner=lambda command, **kwargs:
                        curl_calls.append(command))
            self.assertEqual(curl_calls, [])

    def test_rejects_unvalidated_topk_graph(self):
        validate_topk_graph({'Tile': 3, 'GatherElements': 3})
        with self.assertRaises(RuntimeError):
            validate_topk_graph({
                'Broadcast': 3,
                'GatherElements': 4,
            })

    def test_pins_local_source_without_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'incoming.pt'
            source.write_bytes(b'pinned checkpoint')
            sources_dir = root / 'sources'
            sources_dir.mkdir()
            records = {}

            pin_one(
                sources_dir, 'n', str(source), 'AGPL-3.0',
                records, PINNED_VERSIONS, False)

            target = sources_dir / 'yolo26n-seg.pt'
            self.assertEqual(target.read_bytes(), source.read_bytes())
            manifest = json.loads(
                (sources_dir / 'sources.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['sources'][0]['sha256'], sha256_file(source))
            self.assertEqual(manifest['schema_version'], 2)
            self.assertEqual(
                manifest['manifest_writer_versions'], PINNED_VERSIONS)
            self.assertEqual(
                manifest['sources'][0]['download_versions'],
                PINNED_VERSIONS)

            pin_one(
                sources_dir, 'n', str(source), 'AGPL-3.0',
                records, PINNED_VERSIONS, True)
            with self.assertRaises(FileExistsError):
                pin_one(
                    sources_dir, 'n', str(source), 'AGPL-3.0',
                    records, PINNED_VERSIONS, False)

    def test_rejects_source_before_promotion_when_hash_differs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'incoming.pt'
            source.write_bytes(b'unexpected checkpoint')
            sources_dir = root / 'sources'
            sources_dir.mkdir()

            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                pin_one(
                    sources_dir, 'n', str(source), 'AGPL-3.0',
                    {}, PINNED_VERSIONS, False,
                    expected_sha256='0' * 64,
                    expected_bytes=source.stat().st_size)
            self.assertFalse((sources_dir / 'yolo26n-seg.pt').exists())

    def test_calibration_identity_is_sorted_and_content_addressed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'b.png').write_bytes(b'second')
            (root / 'a.jpg').write_bytes(b'first')
            write_json_atomic(
                root / 'manifest.json',
                {
                    'status': 'complete',
                    'dataset': 'test-set',
                    'archive_sha256': 'archive-hash',
                    'image_count': 2,
                    'images': [
                        {
                            'file': 'a.jpg',
                            'bytes': 5,
                            'sha256': sha256_file(root / 'a.jpg'),
                        },
                        {
                            'file': 'b.png',
                            'bytes': 6,
                            'sha256': sha256_file(root / 'b.png'),
                        },
                    ],
                })

            first = build_calibration_manifest(root)
            second = build_calibration_manifest(root)

            self.assertEqual(first['sha256'], second['sha256'])
            self.assertEqual(
                [record['path'] for record in first['images']],
                ['a.jpg', 'b.png'])
            self.assertEqual(
                first['source_manifest']['dataset'], 'test-set')
            self.assertEqual(
                first['source_manifest']['archive_sha256'], 'archive-hash')
            (root / 'a.jpg').write_bytes(b'changed')
            with self.assertRaises(ValueError):
                build_calibration_manifest(root)

    def test_generated_metadata_exposes_auditor_version_and_date(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'metadata.yaml'
            spec = build_specs(('n',), ('int8',), (4,), (1280,))[0]
            append_metadata(
                path, spec, {'sha256': 'source-hash'},
                PINNED_VERSIONS, {'sha256': 'calibration-hash'})
            text = path.read_text(encoding='utf-8')

            self.assertIn("date: '", text)
            self.assertIn(
                'version: ' + PINNED_VERSIONS['ultralytics'], text)
            self.assertIn('batch: 4', text)
            self.assertIn('- 1280', text)
            self.assertIn('semantic_vision_metadata_schema: 2', text)
            self.assertIn('NUM_CLASSES: 80', text)
            self.assertIn('DETECTION_SIZE: 38', text)
            self.assertIn('SEGMENTATION_CHANNELS: 32', text)
            self.assertIn('SEGMENTATION_SIZE: 320', text)

    def test_int8_plan_requires_matching_fp16_artifact(self):
        with tempfile.TemporaryDirectory() as directory:
            specs = build_specs(('n',), ('int8',), (2,), (320,))
            sources = {'n': {'sha256': 'source-hash'}}
            with self.assertRaises(RuntimeError):
                validate_int8_dependencies(
                    specs, sources, PINNED_VERSIONS, Path(directory))

            planned = build_specs(
                ('n',), ('fp16', 'int8'), (2,), (320,))
            validate_int8_dependencies(
                planned, sources, PINNED_VERSIONS, Path(directory))

    def test_resume_requires_complete_untampered_artifact(self):
        with tempfile.TemporaryDirectory() as directory:
            spec = build_specs(('n',), ('fp16',), (2,), (320,))[0]
            staging = Path(directory)
            artifact = staging / spec['directory']
            artifact.mkdir()
            source = {'sha256': 'source-hash'}
            for name, data in (
                ('yolo26n-seg.xml', b'xml'),
                ('yolo26n-seg.bin', b'bin'),
                ('metadata.yaml', b'metadata'),
            ):
                (artifact / name).write_bytes(data)
            files = [
                file_record(artifact / 'yolo26n-seg.xml'),
                file_record(artifact / 'yolo26n-seg.bin'),
                file_record(artifact / 'metadata.yaml'),
            ]
            write_json_atomic(
                artifact / 'artifact_manifest.json',
                {
                    'status': 'complete',
                    'identity': spec,
                    'source': source,
                    'versions': PINNED_VERSIONS,
                    'files': files,
                })

            self.assertTrue(verify_complete_artifact(
                artifact, spec, source, PINNED_VERSIONS))
            self.assertEqual(
                promote_one(
                    spec, source, PINNED_VERSIONS, staging,
                    None, (), 1, 0, True),
                'skipped')
            with self.assertRaises(FileExistsError):
                promote_one(
                    spec, source, PINNED_VERSIONS, staging,
                    None, (), 1, 0, False)
            (artifact / 'yolo26n-seg.bin').write_bytes(b'tampered')
            self.assertFalse(verify_complete_artifact(
                artifact, spec, source, PINNED_VERSIONS))

    def test_tree_verifier_rejects_tampered_generated_file(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = build_specs(('n',), ('fp16',), (2,), (640,))[0]
            artifact = root / spec['directory']
            artifact.mkdir()
            records = []
            for name, data in (
                ('yolo26n-seg.xml', b'xml'),
                ('yolo26n-seg.bin', b'bin'),
                ('metadata.yaml', b'metadata'),
            ):
                path = artifact / name
                path.write_bytes(data)
                records.append(file_record(path))
            write_json_atomic(
                artifact / 'artifact_manifest.json',
                {
                    'status': 'complete',
                    'identity': spec,
                    'files': records,
                })
            verify_artifact(root, spec)
            (artifact / 'yolo26n-seg.bin').write_bytes(b'tampered')
            with self.assertRaisesRegex(ValueError, 'byte count mismatch'):
                verify_artifact(root, spec)

    def test_generator_dry_run_has_no_output_side_effect(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sources = root / 'sources'
            sources.mkdir()
            checkpoint = sources / 'yolo26n-seg.pt'
            checkpoint.write_bytes(b'checkpoint')
            write_json_atomic(
                sources / 'sources.json',
                {
                    'schema_version': 1,
                    'pinned_versions': PINNED_VERSIONS,
                    'sources': [{
                        'size': 'n',
                        'model': 'yolo26n-seg',
                        'source': 'test',
                        'license': 'AGPL-3.0',
                        'file': checkpoint.name,
                        'bytes': checkpoint.stat().st_size,
                        'sha256': sha256_file(checkpoint),
                    }],
                })
            staging = root / 'staging'
            completed = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPTS / 'generate_yolo26_models.py'),
                    '--sources-dir', str(sources),
                    '--staging-dir', str(staging),
                    '--sizes', 'n',
                    '--precisions', 'fp16',
                    '--batches', '1,2',
                    '--resolutions', '320',
                    '--dry-run',
                ],
                text=True,
                capture_output=True,
                check=False,
            )

            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertIn('artifacts=2', completed.stdout)
            self.assertFalse(staging.exists())


if __name__ == '__main__':
    unittest.main()
