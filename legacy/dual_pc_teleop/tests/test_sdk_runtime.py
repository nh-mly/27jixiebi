"""Exercise runtime path preparation with dummy DLL files, never hardware."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "can"))
from sdk_runtime import prepare_windows_sdk


class SdkRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.source = self.root / "中文副本"
        self.source.mkdir()
        self.sdk = self.source / "dm_device.dll"
        self.usb = self.source / "libusb-1.0.dll"
        self.sdk.write_bytes(b"dummy-sdk")
        self.usb.write_bytes(b"dummy-usb")
        self.cache = self.root / "ascii-cache"

    def test_unicode_sdk_and_usb_staged_together(self):
        result = prepare_windows_sdk(self.sdk, self.cache)
        self.assertTrue(str(result).isascii())
        self.assertEqual(result.read_bytes(), b"dummy-sdk")
        self.assertEqual(result.with_name(self.usb.name).read_bytes(), b"dummy-usb")
        self.assertEqual(self.sdk.read_bytes(), b"dummy-sdk")
        self.assertEqual(self.usb.read_bytes(), b"dummy-usb")

    def test_ascii_original_not_copied(self):
        sdk = self.root / "dm_device.dll"
        sdk.write_bytes(b"ascii-sdk")
        self.assertEqual(prepare_windows_sdk(sdk, self.cache), sdk.resolve())
        self.assertFalse(self.cache.exists())

    def test_repeat_uses_identical_path_without_rewriting(self):
        first = prepare_windows_sdk(self.sdk, self.cache)
        with patch("sdk_runtime.os.replace", side_effect=AssertionError("unneeded rewrite")):
            second = prepare_windows_sdk(self.sdk, self.cache)
        self.assertEqual(first, second)

    def test_sdk_or_usb_update_creates_new_cache(self):
        first = prepare_windows_sdk(self.sdk, self.cache)
        self.sdk.write_bytes(b"sdk-v2")
        second = prepare_windows_sdk(self.sdk, self.cache)
        self.assertNotEqual(first, second)
        self.usb.write_bytes(b"usb-v2")
        third = prepare_windows_sdk(self.sdk, self.cache)
        self.assertNotEqual(second, third)
        self.assertEqual(first.read_bytes(), b"dummy-sdk")

    def test_corrupted_cache_repaired(self):
        first = prepare_windows_sdk(self.sdk, self.cache)
        first.write_bytes(b"bad")
        result = prepare_windows_sdk(self.sdk, self.cache)
        self.assertEqual(result.read_bytes(), b"dummy-sdk")

    def test_missing_source_not_created(self):
        with self.assertRaises(FileNotFoundError):
            prepare_windows_sdk(self.source / "missing.dll", self.cache)
        self.assertFalse(self.cache.exists())

    def test_non_ascii_cache_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "not ASCII"):
            prepare_windows_sdk(self.sdk, self.root / "缓存")


if __name__ == "__main__":
    unittest.main()
