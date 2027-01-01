import argparse
import re
from pathlib import Path

MOSI_RE = re.compile(r"^(\d+)-(\d+)\s+SPI:\s*MOSI transfers:\s*(.+)$")
MISO_RE = re.compile(r"^(\d+)-(\d+)\s+SPI:\s*MISO transfers:\s*(.+)$")


def load_miso(path: Path) -> list[tuple[int, int, str]]:
    entries: list[tuple[int, int, str]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = MISO_RE.match(line.strip())
        if not m:
            continue
        start, end = int(m.group(1)), int(m.group(2))
        payload = m.group(3).strip().upper()
        entries.append((start, end, payload))
    return entries


def find_miso(
        start: int,
        end: int,
        miso_entries: list[tuple[int, int, str]],
        tol: int = 0,
) -> list[str]:
    exact = [
        f"{s}-{e}: {p}"
        for s, e, p in miso_entries
        if abs(s - start) <= tol and abs(e - end) <= tol
    ]
    if exact:
        return exact

    overlap = [
        f"{s}-{e}: {p}"
        for s, e, p in miso_entries
        if max(start, s) <= min(end, e)
    ]
    return overlap


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extract 0A MOSI transfers and matching MISO bytes."
    )
    parser.add_argument("mosi_files", nargs="+", help="MOSI log file(s)")
    parser.add_argument(
        "--miso",
        nargs="+",
        default=[],
        help="MISO log file(s) (1 shared file, or 1 per MOSI file)",
    )
    parser.add_argument(
        "--tol",
        type=int,
        default=0,
        help="Sample tolerance for exact-span matching (default: 0)",
    )
    args = parser.parse_args()

    miso_per_file: list[list[tuple[int, int, str]]] = []
    if len(args.miso) == 1 and len(args.mosi_files) > 1:
        shared = load_miso(Path(args.miso[0]))
        miso_per_file = [shared for _ in args.mosi_files]
    else:
        for i in range(len(args.mosi_files)):
            if i < len(args.miso):
                miso_per_file.append(load_miso(Path(args.miso[i])))
            else:
                miso_per_file.append([])

    for mosi_arg, miso_entries in zip(args.mosi_files, miso_per_file):
        path = Path(mosi_arg)
        if not path.exists():
            print(f"[ERR] Missing file: {path}")
            continue

        hits: list[tuple[int, int, str]] = []
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            m = MOSI_RE.match(line.strip())
            if not m:
                continue
            start, end = int(m.group(1)), int(m.group(2))
            tokens = m.group(3).strip().upper().split()
            if tokens and tokens[0] == "0A":
                val = " ".join(tokens[1:]) if len(tokens) > 1 else "<NO_VAL>"
                hits.append((start, end, val))

        print(f"=== {path.name} ({len(hits)} hits) ===")
        for start, end, val in hits:
            matched = find_miso(start, end, miso_entries, tol=args.tol)
            miso_str = " | ".join(matched) if matched else "<NONE>"
            print(f"  {start}-{end}: MOSI 0A {val}  ||  MISO: {miso_str}")


if __name__ == "__main__":
    main()