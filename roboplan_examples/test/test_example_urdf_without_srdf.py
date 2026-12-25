import subprocess
import sys
from pathlib import Path


def test_example_urdf_without_srdf() -> None:
    script = (
        Path(__file__).resolve().parent.parent
        / "python"
        / "example_urdf_without_srdf.py"
    )
    result = subprocess.run(
        [sys.executable, str(script)],
        check=True,
        capture_output=True,
        text=True,
    )
    assert "Collisions at home after setCollisions(): False" in result.stdout
    assert "trajectory duration:" in result.stdout
