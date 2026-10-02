"""Small checks for config values."""

def require_positive(name: str, value: float) -> None:
    """Value must be > 0 (s.t. NaN fails too)."""
    if not value > 0:
        raise ValueError(f"{name} must be > 0, got {value}")


def require_non_negative(name: str, value: float) -> None:
    """Value must be >= 0 (s.t. NaN fails too)."""
    if not value >= 0:
        raise ValueError(f"{name} must be >= 0, got {value}")
