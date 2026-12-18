"""Rebuild and compare the archived TWIFT results without touching the originals."""

import csv
import hashlib
import json
from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory

if __package__:
    from . import analyze, audit_recordings
else:
    import analyze
    import audit_recordings

ROOT = Path(__file__).resolve().parent
TABLES = ("attempts", "per_trial", "summary", "recording_audit", "cup_windows", "tsf_phases")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate():
    with (ROOT / "results/recording_audit.csv").open(encoding="utf-8", newline="") as stream:
        ledger = list(csv.DictReader(stream))
    folders = {p.name for p in (ROOT / "raw").iterdir() if p.is_dir()}
    if folders != {r["trial_id"] for r in ledger} or len(ledger) != len(folders):
        raise ValueError("The audit and raw directories cover different trials. Use a clean snapshot.")
    sketch = ROOT.parent / "firmware/uno_servo_check"
    controller = hashlib.sha256(b"".join((sketch / name).read_bytes()
                                for name in ("force_follow.h", "uno_servo_check.ino"))).hexdigest()
    frames = 0
    for row in ledger:
        folder = ROOT / "raw" / row["trial_id"]
        for filename in ("samples.csv", "metadata.json"):
            if digest(folder / filename) != row[Path(filename).stem + "_sha256"]:
                raise ValueError(f"Changed raw file {folder / filename}")
        meta = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
        if meta["controller_sha256"] != controller:
            raise ValueError(f"Firmware source digest mismatch in {folder.name}")
        frames += meta["rows"]
    print(f"Verified {len(ledger)} recording pairs, {frames:,} frames and firmware source digest.")
    with TemporaryDirectory() as tmp:
        scratch = Path(tmp)
        copytree(ROOT / "raw", scratch / "raw")
        total, kept, traces = analyze.analyze(scratch, figures=False)
        audit_recordings.audit(scratch)
        for name in TABLES:
            relative = Path("results") / (name + ".csv")
            if digest(scratch / relative) != digest(ROOT / relative):
                raise ValueError(f"Recomputed table differs from {relative}")
    print(f"All {len(TABLES)} tables match. {kept}/{total} recordings retained, {traces} scored finger traces.")


if __name__ == "__main__":
    validate()
