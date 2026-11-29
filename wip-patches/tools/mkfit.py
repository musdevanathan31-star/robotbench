"""Build a fit-check file: the flat robot copy plus one attachment.
usage: mkfit.py OUT ATTACHMENT_PATH ALIAS "stmt" ["stmt" ...]
Each stmt is one connect list item without the leading '- ', e.g.
"{mount: att.hang_r, on: front_frame_pin_1.a}". 'use' is added for you."""
import sys, pathlib
import os
base = pathlib.Path(__file__).resolve().parent.parent / "fit" / os.environ.get("FIT_BASE", "robot_base.tdl.yaml")
out, att, alias, stmts = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
text = base.read_text(encoding="utf-8")
text = text.replace("imports:\n", f"imports:\n  {alias}: {pathlib.Path(att).resolve().as_posix()}\n", 1)
lines = [f"  - {{use: {alias}, as: {alias}, step: true}}"] + [f"  - {s}" for s in stmts]
marker = "\nelectronics:"
assert marker in text
text = text.replace(marker, "\n" + "\n".join(lines) + "\n" + marker, 1)
pathlib.Path(out).write_text(text, encoding="utf-8")
