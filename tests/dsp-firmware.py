#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Check the DSP firmware loader with reliaBIOS's generated SNES test cart.

Usage: tests/dsp-firmware.py RELIABIOS CORE

RELIABIOS is a checkout of reliaBIOS that includes the test cartridge (testcarts/snesdsp), which this
repository doesn't have. The expected answers and the Python modules that run the core come from there.
The version bios/dsp1.c was made from is in bios/dsp1-source/source.toml. ca65 and ld65 (cc65) must be on
PATH to build the cartridge. CORE is arq_snes_libretro built for this computer. No game or original
firmware is needed.
"""
import argparse
import ctypes
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


def synthetic_firmware(marker):
    # A one-command fixture. It lets the cart read a marker for its first
    # result (2Fh), then stops. There is no DSP arithmetic in this image.
    from upd7725 import asm

    return asm.assemble_text(f"""
        ld sr, 0x0400
        ld dr, 0x0080
        jrqm $
        mov non, dr
        ld sr, 0
        jrqm $
        mov non, drnf
        ld dr, {marker}
        jrqm $
        ld sr, 0x0400
        ld dr, 0x0080
        jmp $
    """).to_bytes()


def retitle(cart, title):
    image = bytearray(cart.read_bytes())
    image[0x7fc0:0x7fd5] = title.ljust(21, b" ")
    # Both checksum fields contribute a fixed sum of 510 to a LoROM bank.
    image[0x7fdc:0x7fe0] = b"\xff\xff\0\0"
    checksum = sum(image) & 0xffff
    image[0x7fdc:0x7fe0] = (checksum ^ 0xffff).to_bytes(2, "little") + checksum.to_bytes(2, "little")
    return bytes(image)


def run_tests(reliabios, core_path):
    sys.path.insert(0, str(reliabios / "testcarts/snesdsp"))
    import check as dspcheck
    from emuboot.libretro import Core, EmuError, MEMORY_SYSTEM_RAM

    class Message(ctypes.Structure):
        _fields_ = [("text", ctypes.c_char_p), ("frames", ctypes.c_uint)]

    class TestCore(Core):
        def __init__(self, system):
            self.messages = []
            super().__init__(str(core_path), str(system), defaults=True)

        def _env(self, command, data):
            if command == 6:  # RETRO_ENVIRONMENT_SET_MESSAGE
                message = ctypes.cast(data, ctypes.POINTER(Message)).contents
                self.messages.append(message.text.decode())
                return True
            return super()._env(command, data)

    class Firmware(unittest.TestCase):
        @classmethod
        def setUpClass(cls):
            work = tempfile.TemporaryDirectory(prefix="arqsnes-dsp-cart-")
            cls.addClassCleanup(work.cleanup)
            cls.cart = Path(work.name) / "snesdsp-check.sfc"
            subprocess.run([reliabios / "testcarts/snesdsp/build.sh", str(cls.cart.parent)], check=True)
            # Synthetic printable titles chosen to hit the loader's DSP-1 and DSP-2 title CRCs.
            cls.dsp1_cart = cls.cart.with_name("dsp1-check.sfc")
            cls.dsp1_cart.write_bytes(retitle(cls.cart, b"DSP1DH>3:b"))
            cls.dsp2_cart = cls.cart.with_name("dsp2-check.sfc")
            cls.dsp2_cart.write_bytes(retitle(cls.cart, b'DSP-TESTAK(=yX'))

        def setUp(self):
            work = tempfile.TemporaryDirectory(prefix="arqsnes-dsp-system-")
            self.addCleanup(work.cleanup)
            self.system = Path(work.name)
            self.core = TestCore(self.system)
            self.addCleanup(self.core.close)

        def check_builtin(self, cart, revision):
            self.assertEqual(list(self.system.iterdir()), [])
            self.core.load(str(cart))
            self.core.run(dspcheck.FRAMES)
            size = dspcheck.RESULTS_AT + 2 * sum(case[2] for case in dspcheck.CASES)
            words = dspcheck.results(self.core.memory(MEMORY_SYSTEM_RAM, 0, size))
            expected = dspcheck.expected(revision)
            differences = dspcheck.compare(words, expected)
            self.assertEqual(differences[:10], [], f"{revision}: {len(differences)} differences")
            print(f"  {revision}: {len(words)} words from {len(dspcheck.CASES)} commands with an empty system folder",
                  flush=True)

        def check_marker(self, marker, cart=None):
            self.core.load(str(cart or self.cart))
            self.core.run(8)
            first = self.core.memory(MEMORY_SYSTEM_RAM, dspcheck.RESULTS_AT, 2)
            self.assertEqual(int.from_bytes(first, "little"), marker)

        def test_builtin_dsp1(self):
            self.check_builtin(self.dsp1_cart, "dsp1")

        def test_builtin_dsp1b(self):
            self.check_builtin(self.cart, "dsp1b")

        def restore(self, state):
            load = self.core.lib.retro_unserialize
            load.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
            load.restype = ctypes.c_bool
            return load(ctypes.create_string_buffer(state), len(state))

        def test_state_rejects_other_firmware_without_changing_the_game(self):
            self.core.load(str(self.cart))
            self.core.run(1)
            original = self.core.serialize()
            self.core.close()

            (self.system / "dsp1b.rom").write_bytes(synthetic_firmware(0xb101))
            self.core = TestCore(self.system)
            self.addCleanup(self.core.close)
            self.core.load(str(self.cart))
            self.core.run(2)
            running = self.core.serialize()
            self.assertTrue(original and running)
            self.assertFalse(self.restore(original))
            self.assertTrue(any("different NEC DSP firmware" in line for line in self.core.messages))
            self.assertEqual(self.core.serialize(), running)
            self.assertTrue(self.restore(running))

            # Version 15 can have the 40-byte keypad trailer but has no firmware digest.
            trailer_at = len(original) - 40
            legacy = original[:4] + (15).to_bytes(4, "little") + original[8:trailer_at - 32] + original[trailer_at:]
            self.assertTrue(self.restore(legacy))

        def test_dsp2_still_needs_firmware(self):
            with self.assertRaises(EmuError):
                self.core.load(str(self.dsp2_cart))
            self.assertTrue(any("needs dsp2.rom" in message for message in self.core.messages), self.core.messages)

        def test_split_files_override_builtin(self):
            image = synthetic_firmware(0xb102)
            (self.system / "dsp1b.program.rom").write_bytes(image[:6144])
            (self.system / "dsp1b.data.rom").write_bytes(image[6144:])
            self.check_marker(0xb102)

        def test_system_file_wins_over_split_and_builtin(self):
            image = synthetic_firmware(0xb102)
            (self.system / "dsp1b.program.rom").write_bytes(image[:6144])
            (self.system / "dsp1b.data.rom").write_bytes(image[6144:])
            (self.system / "dsp1b.rom").write_bytes(synthetic_firmware(0xb101))
            self.check_marker(0xb101)

        def test_appended_firmware_wins_over_system_file(self):
            (self.system / "dsp1b.rom").write_bytes(synthetic_firmware(0xb101))
            appended = self.system.parent / (self.system.name + "-appended.sfc")
            self.addCleanup(appended.unlink, missing_ok=True)
            appended.write_bytes(self.cart.read_bytes() + synthetic_firmware(0xb103))
            self.check_marker(0xb103, appended)

    return unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Firmware)).wasSuccessful()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("reliabios", type=Path)
    parser.add_argument("core", type=Path)
    args = parser.parse_args()
    raise SystemExit(0 if run_tests(args.reliabios.resolve(), args.core.resolve()) else 1)
