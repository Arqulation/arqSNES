# Built-in DSP-1 firmware

The two 8 KiB images in `dsp1.c` come from reliaBIOS 1.0.0 and use MPL-2.0.
The [source and build tools](dsp1-source/) are included here, with the version
and commit in `dsp1-source/source.toml`. See the [MPL-2.0 license](../LICENSES/MPL-2.0.txt).

Run the following with Bash and Python 3.11 or newer. It assembles both
revisions from the included program, macros, and table generator, then writes
`bios/dsp1.c`.

    python3 bios/refresh-dsp1.py

To use a reliaBIOS stable release zip, pass `--release /path/to/reliabios.zip`.
The script compares both images in the zip byte for byte with its fresh build
before using them.

To run the command and firmware-loading checks against a built libretro core,
use a checkout of reliaBIOS that includes the test cartridge, with `ca65` and
`ld65` on PATH.

    python3 tests/dsp-firmware.py ../reliaBIOS build/arq_snes_libretro.so
