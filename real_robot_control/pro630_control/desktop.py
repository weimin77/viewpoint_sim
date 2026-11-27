"""Start the real-robot workstation."""

from .workstation.app import Workstation, main

__all__ = ["Workstation", "main"]


if __name__ == "__main__":
    raise SystemExit(main())
