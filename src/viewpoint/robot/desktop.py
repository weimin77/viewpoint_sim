"""Start the real-robot workstation."""

from viewpoint.gui.desktop.workstation.app import Workstation, main

__all__ = ["Workstation", "main"]


if __name__ == "__main__":
    raise SystemExit(main())
