"""
Helpers for resolving the local lerobot source checkout.
"""
from pathlib import Path
import sys
from typing import Optional


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def resolve_lerobot_repo_path(preferred_repo_path: Optional[str] = None) -> Path:
    """Return the first existing lerobot checkout path."""
    candidates = []

    if preferred_repo_path:
        candidates.append(Path(preferred_repo_path).expanduser())

    candidates.extend(
        [
            PROJECT_ROOT / "third_party" / "lerobot",
            PROJECT_ROOT / "vendor" / "lerobot",
            Path.home() / "workspace" / "lerobot",
        ]
    )

    for candidate in candidates:
        if (candidate / "src" / "lerobot").exists():
            return candidate

    searched = ", ".join(str(path) for path in candidates)
    raise FileNotFoundError(
        f"Unable to locate lerobot source checkout. Checked: {searched}"
    )


def ensure_lerobot_on_path(preferred_repo_path: Optional[str] = None) -> Path:
    """Insert the resolved lerobot src directory into sys.path once."""
    repo_path = resolve_lerobot_repo_path(preferred_repo_path)
    src_path = repo_path / "src"

    if str(src_path) not in sys.path:
        sys.path.insert(0, str(src_path))

    return repo_path
