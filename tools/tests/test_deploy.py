#!/usr/bin/env python3
from __future__ import annotations

import importlib.util
import json
import types
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


MODULE_PATH = Path(__file__).resolve().parents[1] / "deploy.py"
SPEC = importlib.util.spec_from_file_location("podbay_deploy", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
DEPLOY = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = DEPLOY
SPEC.loader.exec_module(DEPLOY)


class WireSocket:
    def __init__(self, data):
        self.data = bytearray(data)
        self.sent = []
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def recv(self, n):
        result = bytes(self.data[:n]); del self.data[:n]; return result
    def sendall(self, data): self.sent.append(data)

class ShutdownSessionTests(unittest.TestCase):
    def test_new_service_shutdown_requires_live_maintenance_lease(self):
        credential = "ab" * 16
        probe = WireSocket(b"OK SESSION_CAPS 1 PRIORITY_U16\n")
        event = dict(schema="podbay.event.v1", event="lease_granted", session=4, epoch=9, credential=credential)
        session = WireSocket(json.dumps(event).encode() + b"\n")
        control = WireSocket(b"OK LEASE\nOK SHUTDOWN\n")
        with mock.patch.object(DEPLOY.socket, "create_connection", side_effect=[probe, session, control]):
            DEPLOY.shutdown_source_service(types.SimpleNamespace(host="camera"))
        self.assertEqual(session.sent, [b"SESSION 1\nREQUEST 65535\n"])
        self.assertEqual(control.sent, [f"LEASE 4 9 {credential}\n".encode(), b"SHUTDOWN\n"])

    def test_old_service_migration_uses_legacy_shutdown(self):
        probe = WireSocket(b"ERR smart-roi session required\n")
        control = WireSocket(b"OK SHUTDOWN\n")
        with mock.patch.object(DEPLOY.socket, "create_connection", side_effect=[probe, control]):
            DEPLOY.shutdown_source_service(types.SimpleNamespace(host="camera"))
        self.assertEqual(control.sent, [b"SHUTDOWN\n"])

    def test_new_service_does_not_fall_back_when_lease_is_rejected(self):
        probe = WireSocket(b"OK SESSION_CAPS 1 PRIORITY_U16\n")
        session = WireSocket(b'{"schema":"podbay.event.v1","event":"error"}\n')
        with mock.patch.object(DEPLOY.socket, "create_connection", side_effect=[probe, session]) as connect:
            with self.assertRaises(RuntimeError):
                DEPLOY.shutdown_source_service(types.SimpleNamespace(host="camera"))
        self.assertEqual(connect.call_count, 2)


class DeployProviderTests(unittest.TestCase):
    def test_source_provider_is_the_only_build_path(self) -> None:
        args = DEPLOY.parse_args(
            [
                "build",
                "--output-dir",
                "/tmp/result",
                "--kernel-build",
                "/tmp/kernel",
            ]
        )
        self.assertFalse(hasattr(args, "sensor_provider"))
        self.assertEqual(args.kernel_build, Path("/tmp/kernel"))

    def test_source_provider_arguments(self) -> None:
        args = DEPLOY.parse_args(
            [
                "deploy",
                "--accept-camera-changes",
                "--kernel-build",
                "/tmp/kernel",
            ]
        )
        self.assertEqual(args.kernel_build, Path("/tmp/kernel"))
        self.assertIsNotNone(args.artifact_cache)

    def test_artifact_cache_can_be_disabled_explicitly(self) -> None:
        args = DEPLOY.parse_args(
            [
                "deploy",
                "--accept-camera-changes",
                "--kernel-build",
                "/tmp/kernel",
                "--no-artifact-cache",
            ]
        )
        self.assertIsNone(args.artifact_cache)

    def test_artifact_cache_key_is_content_addressed(self) -> None:
        first = {"schema": "test", "source": {"a": "1", "b": "2"}}
        reordered = {"source": {"b": "2", "a": "1"}, "schema": "test"}
        changed = {"schema": "test", "source": {"a": "1", "b": "3"}}
        self.assertEqual(
            DEPLOY.artifact_cache_key(first),
            DEPLOY.artifact_cache_key(reordered),
        )
        self.assertNotEqual(
            DEPLOY.artifact_cache_key(first),
            DEPLOY.artifact_cache_key(changed),
        )

    def test_artifact_cache_refuses_the_source_repository(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "inside the source repository"):
            DEPLOY.resolved_cache_root(DEPLOY.REPOSITORY / "generated")

    def test_artifact_cache_round_trip_and_corruption_rejection(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "source"
            destination = root / "destination"
            source.mkdir()
            destination.mkdir()
            service = source / "service"
            module = source / "module.ko"
            service.write_bytes(b"source-authored-service")
            module.write_bytes(b"source-authored-module")
            build_inputs = {"schema": "test", "source": {"a": "1"}}
            key = DEPLOY.artifact_cache_key(build_inputs)
            cache = DEPLOY.resolved_cache_root(root / "cache")
            DEPLOY.store_cached_artifacts(
                cache, key, build_inputs, service, module
            )
            with mock.patch.object(
                DEPLOY,
                "canonical_module_sha256",
                return_value=DEPLOY.WARM_PROVIDER_CANONICAL_SHA256,
            ):
                loaded = DEPLOY.load_cached_artifacts(
                    cache, key, build_inputs, destination
                )
                self.assertIsNotNone(loaded)
                assert loaded is not None
                self.assertEqual(loaded[0].read_bytes(), service.read_bytes())
                self.assertEqual(loaded[1].read_bytes(), module.read_bytes())
                (cache / key / "pw203-sensor.ko").write_bytes(b"corrupt")
                self.assertIsNone(
                    DEPLOY.load_cached_artifacts(
                        cache, key, build_inputs, destination
                    )
                )

    def test_source_handoff_is_parameter_free_and_fail_closed(self) -> None:
        variant = DEPLOY.FIRMWARE_VARIANTS[0]
        script = DEPLOY.deployment_script(
            "1" * 64, "2" * 64, variant, DEPLOY.SOURCE_WARM_PROVIDER, "stock"
        )
        self.assertIn('insmod "$module"', script)
        self.assertNotIn('insmod "$module" chmap=', script)
        self.assertIn("grep -q '^podbay_imx582_warm ' /proc/modules", script)
        self.assertIn("camera_state=$(awk", script)
        self.assertIn("trap rollback_on_exit EXIT", script)
        self.assertIn("rollback_needed=0", script)

    def test_source_restart_gracefully_unloads_authored_provider(self) -> None:
        variant = DEPLOY.FIRMWARE_VARIANTS[0]
        script = DEPLOY.deployment_script(
            "1" * 64, "2" * 64, variant, DEPLOY.SOURCE_WARM_PROVIDER, "source"
        )
        self.assertIn("! pidof pw203-camera-service", script)
        self.assertIn("rmmod podbay_imx582_warm", script)
        self.assertNotIn("kill -KILL", script)

    def test_unknown_restart_state_is_rejected(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "unsupported camera runtime"):
            DEPLOY.deployment_script(
                "1" * 64,
                "2" * 64,
                DEPLOY.FIRMWARE_VARIANTS[0],
                DEPLOY.SOURCE_WARM_PROVIDER,
                "unknown",
            )

    def test_source_provider_refuses_unproven_firmware(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "not live-proven"):
            DEPLOY.build_warm_sensor_module(
                Path("/tmp/missing"), Path("/tmp"),
                DEPLOY.FirmwareVariant("unproven", {}, {})
            )


if __name__ == "__main__":
    unittest.main()
