"""
ICD kod üreticisi: icd/messages.yaml -> C başlığı + Python modülü.

    python icd/generate.py

Çıktılar (versiyonlanmaz, elle düzenlenmez):
    icd/generated/icd_messages.h
    icd/generated/messages.py
    icd/generated/__init__.py

Firmware derlemesi (firmware/scripts/usb_middleware.py) ve `import icd`
bu betiği kendiliğinden çağırır; YAML değiştiğinde ayrıca bir şey yapmak
gerekmez.
"""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "messages.yaml")
OUT_DIR = os.path.join(HERE, "generated")
OUT_H = os.path.join(OUT_DIR, "icd_messages.h")
OUT_PY = os.path.join(OUT_DIR, "messages.py")
OUT_INIT = os.path.join(OUT_DIR, "__init__.py")

# tip -> (C tipi, struct formatı, bayt)
TYPES = {
    "u8":  ("uint8_t",  "B", 1),
    "u16": ("uint16_t", "H", 2),
    "u32": ("uint32_t", "I", 4),
    "i32": ("int32_t",  "i", 4),
    "f32": ("float",    "f", 4),
}

HEADER_NOTE = "OTOMATIK URETILDI — icd/messages.yaml'dan icd/generate.py ile. Elle duzenleme."


def parse_type(t):
    """'f32[3]' -> ('f32', 3), 'u8' -> ('u8', 1)"""
    if "[" in t:
        base, n = t.rstrip("]").split("[")
        return base, int(n)
    return t, 1


def load():
    with open(SRC, encoding="utf-8") as f:
        spec = yaml.safe_load(f)
    ids = set()
    for m in spec["messages"]:
        if m["id"] in ids:
            sys.exit(f"ICD hatasi: {m['name']} id {m['id']:#04x} tekrar kullanilmis")
        ids.add(m["id"])
        size = 0
        for fld in m["fields"]:
            base, n = parse_type(fld["type"])
            if base not in TYPES:
                sys.exit(f"ICD hatasi: {m['name']}.{fld['name']} bilinmeyen tip {base}")
            fld["_base"], fld["_n"] = base, n
            if size % TYPES[base][2] != 0:
                sys.exit(f"ICD hatasi: {m['name']}.{fld['name']} hizasiz (ofset {size}); "
                         "buyuk alanlari one, u8'leri sona al")
            size += TYPES[base][2] * n
        if size > 255:
            sys.exit(f"ICD hatasi: {m['name']} {size} bayt; LEN alani tek bayt (<=255)")
        m["_size"] = size
    return spec


def camel(name):
    return "".join(p.capitalize() for p in name.split("_"))


def gen_c(spec):
    L = [f"/* {HEADER_NOTE} */",
         "#ifndef ICD_MESSAGES_H",
         "#define ICD_MESSAGES_H",
         "",
         "#include <stdint.h>",
         "",
         "#define ICD_SYNC0 0xAAu",
         "#define ICD_SYNC1 0x55u",
         ""]
    for fname, flag in spec.get("flags", {}).items():
        L.append(f"/* {fname}: {flag['doc']} */")
        for bit_name, bit in flag["bits"].items():
            L.append(f"#define ICD_{fname.upper()}_{bit_name} (1u << {bit})")
        L.append("")

    max_size = 0
    for m in spec["messages"]:
        up = m["name"].upper()
        L.append(f"#define ICD_MSG_{up}_ID   0x{m['id']:02X}u")
        L.append(f"#define ICD_MSG_{up}_SIZE {m['_size']}u")
        max_size = max(max_size, m["_size"])
    L.append(f"#define ICD_MAX_PAYLOAD   {max_size}u")
    L.append("")
    L.append("#pragma pack(push, 1)")
    for m in spec["messages"]:
        L.append("")
        L.append(f"/* {m['name']} ({m['direction']}, {m['rate_hz']} Hz) */")
        L.append("typedef struct {")
        for fld in m["fields"]:
            ctype = TYPES[fld["_base"]][0]
            arr = f"[{fld['_n']}]" if fld["_n"] > 1 else ""
            L.append(f"    {ctype} {fld['name']}{arr}; /* {fld['doc']} */")
        L.append(f"}} icd_{m['name']}_t;")
    L.append("")
    L.append("#pragma pack(pop)")
    L.append("")
    L.append("/* Boyutlar derleme zamanında doğrulanır; Python tarafı aynısını import'ta yapar. */")
    for m in spec["messages"]:
        L.append(f"_Static_assert(sizeof(icd_{m['name']}_t) == ICD_MSG_{m['name'].upper()}_SIZE, "
                 f"\"icd_{m['name']}_t boyutu ICD ile uyusmuyor\");")
    L.append("")
    L.append("/* Struct'lar bellekten doğrudan kopyalanır; bu yalnız little-endian'da doğrudur. */")
    L.append("#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__")
    L.append("#error \"ICD little-endian bir hedef varsayar\"")
    L.append("#endif")
    L.append("")
    L.append("#endif /* ICD_MESSAGES_H */")
    return "\n".join(L) + "\n"


def gen_py(spec):
    L = [f'"""{HEADER_NOTE}"""',
         "import struct",
         "from dataclasses import dataclass, field",
         "from enum import IntFlag",
         "",
         'SYNC = b"\\xaa\\x55"',
         ""]
    for fname, flag in spec.get("flags", {}).items():
        L.append("")
        L.append(f"class {camel(fname)}(IntFlag):")
        L.append(f'    """{flag["doc"]}"""')
        for bit_name, bit in flag["bits"].items():
            L.append(f"    {bit_name} = 1 << {bit}")
        L.append("")

    for m in spec["messages"]:
        cls = camel(m["name"])
        fmt = "<" + "".join(TYPES[f["_base"]][1] * f["_n"] for f in m["fields"])
        L.append("")
        L.append("@dataclass")
        L.append(f"class {cls}:")
        L.append(f'    """{m["doc"].strip()}"""')
        L.append(f"    MSG_ID = 0x{m['id']:02X}")
        L.append(f'    FORMAT = "{fmt}"')
        L.append(f"    SIZE = {m['_size']}")
        L.append("")
        for f in m["fields"]:
            if f["_n"] > 1:
                zero = "0.0" if f["_base"] == "f32" else "0"
                L.append(f"    {f['name']}: tuple = field(default_factory=lambda: ({zero},) * {f['_n']})"
                         f"  # {f['doc']}")
            else:
                default = "0.0" if f["_base"] == "f32" else "0"
                pytype = "float" if f["_base"] == "f32" else "int"
                L.append(f"    {f['name']}: {pytype} = {default}  # {f['doc']}")
        L.append("")
        L.append("    def pack(self) -> bytes:")
        L.append("        return struct.pack(self.FORMAT,")
        for f in m["fields"]:
            star = "*" if f["_n"] > 1 else ""
            L.append(f"                           {star}self.{f['name']},")
        L.append("                           )")
        L.append("")
        L.append("    @classmethod")
        L.append(f'    def unpack(cls, payload: bytes) -> "{cls}":')
        L.append("        v = struct.unpack(cls.FORMAT, payload)")
        L.append("        return cls(")
        i = 0
        for f in m["fields"]:
            if f["_n"] > 1:
                L.append(f"            {f['name']}=v[{i}:{i + f['_n']}],")
            else:
                L.append(f"            {f['name']}=v[{i}],")
            i += f["_n"]
        L.append("        )")
        L.append("")
        L.append(f'assert struct.calcsize({cls}.FORMAT) == {cls}.SIZE, "{cls} boyutu ICD ile uyusmuyor"')
        L.append("")

    names = ", ".join(camel(m["name"]) for m in spec["messages"])
    L.append("")
    L.append(f"BY_ID = {{c.MSG_ID: c for c in ({names},)}}")
    return "\n".join(L) + "\n"


def write_if_changed(path, text):
    # Aynı içerik yeniden yazılmaz; yoksa firmware her derlemede baştan derlenir.
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            if f.read() == text:
                return False
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return True


def main():
    spec = load()
    os.makedirs(OUT_DIR, exist_ok=True)
    changed = [p for p, t in ((OUT_H, gen_c(spec)),
                              (OUT_PY, gen_py(spec)),
                              (OUT_INIT, f'"""{HEADER_NOTE}"""\n'))
               if write_if_changed(p, t)]
    for p in changed:
        print(f"icd: uretildi {os.path.relpath(p, HERE)}")


if __name__ == "__main__":
    main()
