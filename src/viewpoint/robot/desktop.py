"""Start the real-robot workstation."""

from viewpoint.interfaces import interface


def main() -> int:
    return interface("pro630-workstation")()


if __name__ == "__main__":
    raise SystemExit(main())
