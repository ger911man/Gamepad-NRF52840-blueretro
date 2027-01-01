import re
import sys
from pathlib import Path

LINE_RE = re.compile(r"Times:\s*([0-9.]+)\s*(μs|us|ms)", re.IGNORECASE)

def parse_timings(path: Path) -> list[float]:
    durations_us: list[float] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE_RE.search(line)
        if not m:
            continue
        val = float(m.group(1))
        unit = m.group(2).lower()
        durations_us.append(val * 1000.0 if unit == "ms" else val)
    return durations_us

def main() -> None:
    if len(sys.argv) < 2:
        print("Usage: python quantize_d5.py <timings_file> [quantum_us]")
        sys.exit(1)

    src = Path(sys.argv[1])
    quantum = float(sys.argv[2]) if len(sys.argv) >= 3 else 4.0
    gap_threshold_us = 200.0
    glitch_threshold_us = 2.2

    durations = parse_timings(src)
    tokens: list[str] = []
    counts: dict[str, int] = {}

    for d in durations:
        if d >= gap_threshold_us:
            label = f"GAP({d:.1f}us)"
        elif d < glitch_threshold_us:
            label = f"GLITCH({d:.2f}us)"
        else:
            mult = max(1, round(d / quantum))
            label = f"{mult}x"
        tokens.append(label)
        counts[label] = counts.get(label, 0) + 1

    print(f"File: {src} | Total edges: {len(durations)} | Quantum: {quantum} us")
    print("Counts:", dict(sorted(counts.items())))
    print("Sequence:")
    print(" ".join(tokens))

if __name__ == "__main__":
    main()