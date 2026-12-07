"""Gera os PNGs do ícone da bancada usados pela janela e pela documentação."""

from pathlib import Path

from pendulum_bench.bench_icon import make_icon, write_png

ROOT = Path(__file__).resolve().parents[1]


def main():
    for size in (64, 128):
        pixels = make_icon(size)
        path = ROOT / "assets" / f"bench_icon_{size}.png"
        write_png(path, pixels, size)
        print(path.relative_to(ROOT))


if __name__ == "__main__":
    main()
