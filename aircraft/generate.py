"""
aircraft/<ad>.yaml -> aircraft/generated/aircraft_cfg.h (firmware için).

Kullanım: python aircraft/generate.py <ad>
Firmware derlemesi (firmware/scripts/extra_sources.py) bunu platformio.ini'deki
custom_aircraft ile kendiliğinden çağırır. Alan adı yanlışsa C derleyicisi
yakalar (cfg->yok_alan).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from aircraft import ap_config_values  # noqa: E402

import yaml  # noqa: E402


def main():
    if len(sys.argv) != 2:
        raise SystemExit("kullanim: python aircraft/generate.py <ucak>")
    name = sys.argv[1]
    src = os.path.join(HERE, f"{name}.yaml")
    with open(src, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    vals = ap_config_values(d.get("ap_config"))
    lines = [
        f"/* URETILDI: aircraft/generate.py, kaynak aircraft/{name}.yaml. Elle degistirme. */",
        "#ifndef AIRCRAFT_CFG_H",
        "#define AIRCRAFT_CFG_H",
        '#include "autopilot.h"',
        "",
        f'#define AIRCRAFT_NAME "{name}"',
        "",
        "/* ap_default_config'ten sonra cagrilir: ucaga ozel alanlar. */",
        "static inline void aircraft_config(ap_config *cfg)",
        "{",
    ]
    lines += [f"    cfg->{k} = {v!r}f;" for k, v in vals.items()]
    lines += ["}", "", "#endif", ""]
    text = "\n".join(lines)
    out_dir = os.path.join(HERE, "generated")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "aircraft_cfg.h")
    old = open(out, encoding="utf-8").read() if os.path.exists(out) else None
    if old != text:   # değişmediyse dokunma: gereksiz yeniden derleme olmasın
        with open(out, "w", encoding="utf-8") as f:
            f.write(text)
    print(f"ucak ayari: {name} -> {os.path.relpath(out, os.path.dirname(HERE))}")


if __name__ == "__main__":
    main()
