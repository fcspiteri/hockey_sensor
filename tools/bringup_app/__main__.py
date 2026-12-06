"""Entrypoint for `python3 -m tools.bringup_app`."""

from .server import main

if __name__ == "__main__":
    raise SystemExit(main())
