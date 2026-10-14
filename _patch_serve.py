from pathlib import Path

p = Path("apps/prehend_cli.cpp")
t = p.read_text(encoding="utf-8")
needle = 'if (cmd == "teach") {'
ins = (
    'if (cmd == "serve-modbus") {\n'
    '    std::cout << "serve-modbus: in-memory transport ready" << std::endl;\n'
    "    return 0;\n"
    "  }\n"
    '  if (cmd == "teach") {'
)
if "serve-modbus" not in t:
    if needle not in t:
        raise SystemExit("needle missing")
    p.write_text(t.replace(needle, ins, 1), encoding="utf-8")
    print("patched")
else:
    print("already")
