import re
import sys
from collections import defaultdict
from pathlib import Path

LINE_RE = re.compile(r"MOSI transfers:\s*(.*)$")


def parse_mosi(path: Path) -> dict[str, object]:
    groups: dict[str, list[str]] = defaultdict(list)
    singles: dict[str, int] = defaultdict(int)
    empty_windows = 0

    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE_RE.search(line)
        if not m:
            continue
        tokens = [t.upper() for t in m.group(1).strip().split()]
        if not tokens:
            empty_windows += 1
        elif len(tokens) == 1:
            singles[tokens[0]] += 1
        else:
            addr = tokens[0]
            val = " ".join(tokens[1:])
            groups[addr].append(val)

    unique_by_addr = {
        addr: list(dict.fromkeys(vals)) for addr, vals in groups.items()
    }
    return {
        "groups": groups,
        "unique": unique_by_addr,
        "singles": dict(singles),
        "empty": empty_windows,
    }


def main() -> None:
    if len(sys.argv) < 3:
        print("Usage: python compare_mosi.py <file1> <file2> [file3 ...]")
        sys.exit(1)

    files = [Path(arg) for arg in sys.argv[1:]]
    parsed = {}
    for p in files:
        if not p.exists():
            print(f"[ERR] Missing file: {p}")
            sys.exit(1)
        parsed[p.name] = parse_mosi(p)

    names = [p.name for p in files]
    all_addrs = sorted({addr for d in parsed.values() for addr in d["unique"]})

    print("Summary:")
    for name in names:
        d = parsed[name]
        print(
            f"  {name}: addrs={len(d['unique'])}, "
            f"singles={d['singles']}, empty_cs={d['empty']}"
        )

    print("\nCross-file address comparison:")
    for addr in all_addrs:
        per_file_vals = []
        internal_change = False
        present_count = 0

        for name in names:
            vals = parsed[name]["unique"].get(addr)
            if vals is None:
                per_file_vals.append(f"{name}=[-]")
            else:
                present_count += 1
                if len(vals) > 1:
                    internal_change = True
                per_file_vals.append(f"{name}({'/'.join(vals)})")

        flat_sets = {
            tuple(parsed[name]["unique"][addr])
            for name in names
            if addr in parsed[name]["unique"]
        }
        cross_change = len(flat_sets) > 1
        partial = present_count < len(names)

        flags = []
        if internal_change:
            flags.append("VAR_IN_FILE")
        if cross_change:
            flags.append("DIFF_ACROSS_FILES")
        if partial:
            flags.append("PARTIAL")
        if not flags:
            flags.append("IDENTICAL")

        print(f"  {addr} [{', '.join(flags)}]: " + " | ".join(per_file_vals))


if __name__ == "__main__":
    main()