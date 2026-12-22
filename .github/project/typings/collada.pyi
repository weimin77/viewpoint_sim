class _Asset:
    upaxis: str
    unitmeter: float

class Collada:
    assetInfo: _Asset
    def __init__(self, path: str) -> None: ...
