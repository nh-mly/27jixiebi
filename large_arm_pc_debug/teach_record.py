"""Shortcut: teach_record.py FILE [app.py options and joints]."""
import sys
from app import main

if __name__ == "__main__":
    raise SystemExit(main(["--record", *sys.argv[1:]]))
