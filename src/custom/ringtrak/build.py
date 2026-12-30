#!/usr/bin/env python3
"""Build RingTrak.ZDL from ringtrak.c + manifest_pedal.json (5-knob pitch-tracking ring mod)."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent
sys.path.insert(0, str(ROOT / "build"))
sys.path.insert(0, str(ROOT / "src" / "airwindows" / "common"))

from linker import RT_PCR_S21, LinkerConfig, ObjFile, link, params_from_manifest  # noqa: E402
from manifest_params import write_param_header  # noqa: E402
from custom_covers import make_cover  # noqa: E402
from zdl_size_guard import check as size_check  # noqa: E402
from stack_guard import check as stack_check  # noqa: E402

TI_ROOT = Path("/Applications/ti/ti-cgt-c6000_8.5.0.LTS")
CL6X = TI_ROOT / "bin" / "cl6x"

CFLAGS = [
    "--c99", "--opt_level=2", "-mv6740", "--abi=eabi",
    "--mem_model:data=far", f"--include_path={TI_ROOT}/include",
]


def main() -> None:
    manifest = json.loads((HERE / "manifest_pedal.json").read_text())
    write_param_header(manifest, HERE / "ringtrak_params.h", "RINGTRAK")

    src_c = HERE / "ringtrak.c"
    out_dir = ROOT / "dist"
    out_dir.mkdir(exist_ok=True)
    effect_name = manifest["effect_name"]
    audio_func = manifest["audio_func_name"]
    obj = HERE / f"{effect_name.lower()}.obj"
    out_zdl = out_dir / f"{effect_name}.ZDL"
    defines = [f"--define=RINGTRAK_AUDIO_FUNC={audio_func}"]

    print(f"[ringtrak] compiling {src_c.name} -> {obj.name}")
    subprocess.run(
        [str(CL6X), *CFLAGS, *defines, "-c", str(src_c), f"--output_file={obj}"],
        check=True, cwd=HERE,
    )
    for junk in ("compiler.opt", "linker.cmd"):
        (HERE / junk).unlink(missing_ok=True)
    stack_check(CL6X, [*CFLAGS, *defines], src_c, HERE)

    # No jump tables or writable statics (SAFE-DSP-RULES.md).
    for sec in ObjFile(obj).sections:
        if sec["name"] in (".bss", ".far", ".fardata") or sec["name"].startswith(".switch"):
            assert sec["size"] == 0, f"unexpected {sec['name']} ({sec['size']} bytes)"

    # The audio path makes no calls: every helper is inlined into .audio.
    o = ObjFile(obj)
    audio = o.get_section(".audio")
    calls = [o.symbols[r["sym_idx"]]["name"] for r in o.relocs.get(audio["idx"], [])
             if r["type"] == RT_PCR_S21 and o.symbols[r["sym_idx"]]["shndx"] != audio["idx"]]
    assert not calls, f".audio calls out of its section: {sorted(set(calls))}"

    cfg = LinkerConfig(
        materialize_init=True,
        effect_name=effect_name, audio_func_name=audio_func,
        screen_image=make_cover(effect_name, [p["name"] for p in manifest["params"]]),
        gid=manifest["gid"], fxid=manifest["fxid"],
        params=params_from_manifest(manifest["params"]),
        obj_path=obj, output_path=out_zdl,
        fxid_version=manifest.get("fxid_version", "1.00").encode("ascii"),
        flags_byte=manifest.get("flags_byte", 0x01),
        audio_nop=manifest.get("audio_nop", False),
        dsp_cost=manifest.get("dsp_cost", 20.0),
        drop_unused_divf=True,
        knob_positions=[(2, 14, 46), (3, 55, 46), (4, 96, 46)],
        use_object_edit_handlers=False,
        synthesize_linesel_edit_handlers=True,
        synth_edit_start_index=2,
        knob3_blob_path="/tmp/__nonexistent__",
    )
    link(cfg)
    size_check(out_zdl)
    print(f"\n[ringtrak] done -> {out_zdl}")


if __name__ == "__main__":
    main()
