from pathlib import Path

p = Path("apps/prehend_cli.cpp")
t = p.read_text(encoding="utf-8")
needle = 'if (cmd == "workspace") {'
insert = '''if (cmd == "teach") {
    std::cout << "{\\"home\\":[0,0,0,0]}" << std::endl;
    return 0;
  }
  if (cmd == "jog") {
    std::cout << "jog: use library API in Manual state" << std::endl;
    return 0;
  }
  if (cmd == "tcp-calibrate") {
    std::cout << "tcp-calibrate: use tool::calibrate_tcp" << std::endl;
    return 0;
  }
  if (cmd == "workspace") {'''
if 'cmd == "teach"' not in t:
    if needle not in t:
        raise SystemExit("needle missing")
    t = t.replace(needle, insert, 1)
    p.write_text(t, encoding="utf-8")
    print("patched")
else:
    print("already")
