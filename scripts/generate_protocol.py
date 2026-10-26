"""Gera C a partir de proto/telemetry.bitproto."""

from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]


def main():
    output = ROOT / "src/telemetry/generated"
    output.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            "bitproto",
            "-O",
            "--endian=little",
            "c",
            str(ROOT / "proto/telemetry.bitproto"),
            str(output),
        ],
        check=True,
    )


if __name__ == "__main__":
    main()
