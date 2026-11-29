import sys

p = sys.argv[1]
s = open(p, encoding="utf-8").read()
s = s.replace("\x01", "\\1")
s = s.replace('    return "\n".join(out)\n\n\n# A hub', '    return "\\n".join(out)\n\n\n# A hub')
open(p, "w", encoding="utf-8").write(s)
print("ok")
