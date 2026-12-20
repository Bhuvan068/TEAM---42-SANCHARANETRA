import subprocess
import sys
from pathlib import Path


def test_flake8():
    workspace_root = Path(__file__).resolve().parents[3]
    package_source = workspace_root / "src" / "drone_perception"
    config_file = workspace_root / ".flake8"

    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "flake8",
            "--config",
            str(config_file),
            str(package_source),
        ],
        cwd=str(workspace_root),
        capture_output=True,
        text=True,
    )

    output = result.stdout + result.stderr

    assert result.returncode == 0, (
        "Flake8 found source-code style errors:\n" + output
    )
