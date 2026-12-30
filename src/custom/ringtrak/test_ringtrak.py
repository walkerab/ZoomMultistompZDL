#!/usr/bin/env python3
"""Host tests for RingTrak: python3 src/custom/ringtrak/test_ringtrak.py

The audio function takes the pedal's 32-bit ctx words, so (like
tools/audio_preview/render_release_samples.py) its pointer prologue is swapped
for host memory; test_ringtrak.c then includes that C and checks the tracker,
the knobs, the waves and the labels. Desktop only: says nothing about load,
DSP budget or the pedal.
"""
from __future__ import annotations

import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent
sys.path.insert(0, str(ROOT / "build"))
sys.path.insert(0, str(ROOT / "src" / "airwindows" / "common"))
from manifest_params import write_param_header  # noqa: E402

PROLOGUE = re.compile(r"void \w+\(unsigned int \*ctx\)\s*\{.*?\*magicDst = \*magicSrc;", re.S)
DESC = re.compile(r"volatile unsigned int \*desc = .*?;")


def main() -> int:
    with tempfile.TemporaryDirectory() as t:
        tmp = Path(t)
        write_param_header(json.loads((HERE / "manifest_pedal.json").read_text()),
                           tmp / "ringtrak_params.h", "RINGTRAK")
        code = (HERE / "ringtrak.c").read_text()
        code = code.replace('#include "ringtrak_params.h"', f'#include "{tmp / "ringtrak_params.h"}"')
        assert len(PROLOGUE.findall(code)) == 1 and len(DESC.findall(code)) == 1
        code = PROLOGUE.sub("void host_process(float *params, float *fxBuf, void *arena) {", code, count=1)
        code = DESC.sub("uintptr_t descriptor[2] = {(uintptr_t)arena, (uintptr_t)arena + 65536}; "
                        "uintptr_t *desc = descriptor;", code, count=1)
        (tmp / "kernel.c").write_text(code)
        exe = tmp / "test"
        flags = sys.argv[1:] or ["-O2"]
        subprocess.run(["cc", *flags, "-Wall", "-Wno-unknown-pragmas", "-Wno-unused-function",
                        f"-I{tmp}", "-o", str(exe), str(HERE / "test_ringtrak.c"), "-lm"], check=True)
        return subprocess.run([str(exe)]).returncode


if __name__ == "__main__":
    sys.exit(main())
