import json
import os
import re
import time
from pathlib import Path
from datetime import datetime
from typing import Optional

def read_report_text(path: Path) -> str:
    """
    ChemStation report .TXT files are often UTF-16 LE with BOM.
    Detect BOM and decode appropriately; fall back to UTF-8.
    """
    b = path.read_bytes()
    if b.startswith(b"\xff\xfe") or b.startswith(b"\xfe\xff"):
        return b.decode("utf-16", errors="replace")
    return b.decode("utf-8", errors="replace")

# Path SETTINGS (update these when necessary)
CHEMSTATION_LEO_DATA_DIR = Path(r"C:\Users\Public\Documents\ChemStation\2\Data\AutoGC")
SHARED_OUT_DIR = Path(r"C:\Scripts\GC_Watcher\Processed-Files")  
JOB_ARCHIVE_DIR = Path(r"\\192.168.253.1\\Job Files\_archive")
LAST_JOB_STATE = Path(r"C:\Scripts\GC_Watcher\last_gc_job.json")

POLL_SECONDS = 2.0
REPORT_STABLE_SECONDS = 2.0         # file must stop changing for this long
REPORT_STABLE_TIMEOUT_SECONDS = 180 # max time to wait for report to stabilize

# Local state so we don't re-export the same run folder
PROCESSED_DB = Path("processed_runs.json")

TARGET_SIGNAL_NUMBER = 1
TARGET_SIGNAL_NAME_EXACT = "TCD2 B, Back Signal" #Extracts information only from TCD signal

# load_processed_db() reads processed_runs.json and returns a set[str] of resolved run directory paths. This prevents repeated exports across restarts.
def load_processed_db() -> set[str]:
    if PROCESSED_DB.exists():
        try:
            data = json.loads(PROCESSED_DB.read_text(encoding="utf-8"))
            if isinstance(data, list):
                return set(map(str, data))
        except Exception:
            pass
    return set()

def save_processed_db(processed: set[str]) -> None:
    PROCESSED_DB.write_text(json.dumps(sorted(processed), indent=2), encoding="utf-8")

# Folder + file discovery
def iter_report_files(base: Path) -> list[Path]:
    """
    Find all report.TXT files under the base directory.
    Only keep those that live inside a *.D folder.
    """
    reports = []
    for p in base.rglob("*"):
        if not p.is_file():
            continue
        if p.name.lower() != "report.txt":
            continue

        # report.TXT should live inside a .D folder
        parent = p.parent
        if parent.is_dir() and parent.name.lower().endswith(".d"):
            reports.append(p)

    return reports

def norm_id(p: Path) -> str:
    return os.path.normcase(str(p.resolve()))

def pick_newest_unprocessed_report(base: Path, processed: set[str]) -> Optional[Path]:
    """
    Pick newest report.TXT that we haven't processed yet.
    Use the full report path as the unique ID (since D folder names can repeat).
    """
    candidates = []
    for report in iter_report_files(base):
        run_dir = report.parent
        rid = norm_id(run_dir)
        if rid in processed:
            continue
        try:
            candidates.append((report.stat().st_mtime, report))
        except FileNotFoundError:
            continue

    if not candidates:
        return None

    candidates.sort(key=lambda x: x[0], reverse=True)  # newest first
    return candidates[0][1]

def wait_until_file_stable(p: Path, stable_seconds: float, timeout_seconds: float) -> bool:
    """
    Returns True when file size appears stable for stable_seconds.
    """
    start = time.time()
    last_size = None
    last_change_t = time.time()

    while True:
        if time.time() - start > timeout_seconds:
            return False

        try:
            st = p.stat()
        except FileNotFoundError:
            time.sleep(0.25)
            continue

        size = st.st_size
        if last_size is None or size != last_size:
            last_size = size
            last_change_t = time.time()

        if (time.time() - last_change_t) >= stable_seconds:
            return True

        time.sleep(0.25)


# Report parsing
META_PATTERNS = {
    "data_file": re.compile(r"^\s*Data File\s+(.*)\s*$"),
    "sample_name": re.compile(r"^\s*Sample Name:\s*(.*)\s*$"),
    "injection_date": re.compile(r"^\s*Injection Date\s*:\s*(.*)\s*$"),
    "method": re.compile(r"^\s*Method\s*:\s*(.*)\s*$"),
}

def _norm(s: str) -> str:
    #Normalize whitespace for robust comparisons
    return "".join(s.strip().split())

def parse_external_standard_signal1_only(text: str) -> dict:
    """
    Parse ONLY External Standard Report -> Signal 1: TCD2 B, Back Signal,
    and return only areas. Missing areas become 0.0.

    IMPORTANT: Avoid interpreting the "2" in CO2/O2 as a numeric column value.
    """
    lines = text.splitlines()
    signals: dict[str, dict] = {}

    in_ext = False
    in_target_signal = False
    signal_name_out = None

    target_name_norm = _norm(TARGET_SIGNAL_NAME_EXACT)

    # Split columns by 2+ spaces (matches your report formatting)
    split_cols = re.compile(r"\s{2,}")

    # Number token (scientific notation ok) — but we only apply this to NON-name columns
    num_re = re.compile(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?")

    for ln in lines:
        if "External Standard Report" in ln:
            in_ext = True
            continue

        if in_ext and ("Area Percent Report" in ln or "*** End of Report" in ln):
            break

        if not in_ext:
            continue

        m_sig = re.match(r"^\s*Signal\s+(\d+):\s*(.+?)\s*$", ln)
        if m_sig:
            sig_num = int(m_sig.group(1))
            sig_name = m_sig.group(2).strip()
            sig_name_norm = _norm(sig_name)


            in_target_signal = (sig_num == TARGET_SIGNAL_NUMBER and sig_name_norm == target_name_norm)
            if in_target_signal:
                signal_name_out = sig_name
                signals.setdefault(signal_name_out, {})
            else:
                signal_name_out = None
            continue

        if not in_target_signal or signal_name_out is None:
            continue

        if ln.strip().startswith("Totals"):
            in_target_signal = False
            continue

        s = ln.strip()
        if not s or s.startswith("RetTime") or s.startswith("----") or s.startswith("[min]"):
            continue

        # Split into columns; last column is compound name
        parts = [p for p in split_cols.split(s) if p]
        if len(parts) < 2:
            continue

        name = parts[-1].strip()
        non_name_cols = parts[:-1]  # do NOT parse numbers from name

        # RetTime may be like "1.296 BB" (ret time + type in same field)
        rt_field = non_name_cols[0]
        rt_tokens = rt_field.split()
        if not rt_tokens:
            continue
        try:
            _rt = float(rt_tokens[0])
        except ValueError:
            continue

        # Find the area: first numeric token found AFTER the rt/type field
        area = 0.0
        for col in non_name_cols[1:]:
            # columns may be "-", "-" etc; skip those
            m = num_re.search(col)
            if m:
                area = float(m.group(0))
                break

        signals[signal_name_out][name] = {"area": area}

    return {"signals": signals}


def parse_report_file(report_path: Path) -> dict:
    text = read_report_text(report_path)

    #Parse header
    lines = text.splitlines()
    meta: dict[str,str] = {}
    for ln in lines[:200]:
        for key, pat in META_PATTERNS.items():
            m = pat.match(ln)
            if m and key not in meta:
                meta[key] = m.group(1).strip()
    ext = parse_external_standard_signal1_only(text)

    #ext returns {"signals": {"TCD2 B, Back Signal":{...}}
    ext["meta"] = meta
    return ext

# Flattening for optimizer-friendly JSON
def flatten_to_areas(parsed: dict, duplicate_mode: str = "max") -> dict:
    """
    Produce a simple dict: {"areas": {species: area}}
    If duplicates exist (same species appears multiple times), choose how to combine:
      - "max" (default): keep max area
      - "sum": sum areas
      - "first": keep first encountered
    """
    areas: dict[str, float] = {}

    for signal, by_name in (parsed.get("signals") or {}).items():
        if not isinstance(by_name, dict):
            continue
        for name, row in by_name.items():
            if not isinstance(row, dict):
                continue
            a = float(row.get("area", 0.0) or 0.0)

            if duplicate_mode == "sum":
                areas[name] = areas.get(name, 0.0) + a
            elif duplicate_mode == "first":
                areas.setdefault(name, a)
            else:  # "max"
                if name not in areas or a > areas[name]:
                    areas[name] = a

    return {"areas": areas}

# Atomic JSON write
def safe_mkdir(p: Path) -> None:
    p.mkdir(parents=True, exist_ok=True)

def safe_filename(s: str) -> str:
    return re.sub(r'[^A-Za-z0-9._-]+', '_', s).strip('_')

def atomic_write_json(path: Path, payload: dict) -> None:
    """
    Write JSON to path atomically: write to .tmp then rename.
    """
    safe_mkdir(path.parent)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    # replace() is atomic on most local filesystems; on SMB shares it is typically safe enough for watcher usage
    tmp.replace(path)

def build_output_path(out_dir: Path, run_dir: Path) -> Path:
    # run_dir = ...\AutoSingleRun ...\17-38-44.D
    seq_container = run_dir.parent.name
    fname = f"{safe_filename(seq_container)}__{safe_filename(run_dir.name)}.areas.json"
    return out_dir / fname

def safe_load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))

def chemstation_datafile_key(s: str) -> str:
    """
    Normalize a ChemStation data-file path/string so we can compare jobs to reports.
    """
    s = str(s).strip().replace("/", "\\")
    return os.path.normcase(s)

def extract_report_datafile(parsed: dict) -> str:
    meta = parsed.get("meta", {}) or {}
    return str(meta.get("data_file", "")).strip()

def find_matching_job_for_report(parsed: dict, job_archive_dir: Path) -> dict | None:
    """
    Look through archived *_RUNGC.json files and find the one whose meta/data_file
    matches the report's Data File entry.
    """
    report_data_file = extract_report_datafile(parsed)
    if not report_data_file:
        return None

    report_key = chemstation_datafile_key(report_data_file)

    candidates = sorted(job_archive_dir.glob("*_RUNGC.json"), key=lambda p: p.stat().st_mtime, reverse=True)

    for p in candidates:
        try:
            job = safe_load_json(p)
        except Exception:
            continue

        meta = job.get("meta", {}) or {}

        # Preferred: exact stored ChemStation data-file path in job meta
        job_data_file = str(meta.get("data_file", "")).strip()
        if job_data_file and chemstation_datafile_key(job_data_file) == report_key:
            return job

    return None

def load_last_job_state(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    
# Main loop
def main() -> None:
    print(f"[watch] ChemStation base: {CHEMSTATION_LEO_DATA_DIR}")
    print(f"[watch] Shared out dir:  {SHARED_OUT_DIR}")
    print(f"[watch] Report glob:     report.TXT")
    print("Waiting for next Agilent ChemStation report.TXT file to drop")
    processed = load_processed_db()

    while True:
        try:
            report = pick_newest_unprocessed_report(CHEMSTATION_LEO_DATA_DIR, processed)
            if report is None:
                time.sleep(POLL_SECONDS)
                continue
            #The run directory is the parent .D folder
            run_dir = report.parent
            

            if not wait_until_file_stable(report, REPORT_STABLE_SECONDS, REPORT_STABLE_TIMEOUT_SECONDS):
                print(f"[warn] Report not stable before timeout: {report}")
                time.sleep(POLL_SECONDS)
                continue

            parsed = parse_report_file(report)
            flat = flatten_to_areas(parsed)
            areas = flat.get("areas",{})

            #SANITY CHECK
            if not areas:
                raise RuntimeError(f"No areas parsed from {report}")
            
            if any(a < 0 for a in areas.values()):
                raise RuntimeError("Negative areas detected")
            
            job = find_matching_job_for_report(parsed, JOB_ARCHIVE_DIR)
            if not job:
                job = load_last_job_state(LAST_JOB_STATE)
            if job:
                print(f"[match] matched run_id={job.get('run_id', '')} condition_id={job.get('condition_id', '')}")
            else:
                print(f"[match] no archived job match for data_file={extract_report_datafile(parsed)!r}")

            out_payload = {
                **flat,
                "source_report": str(report),
                "data_file": extract_report_datafile(parsed),
                "sample_name": (parsed.get("meta", {}) or {}).get("sample_name", ""),
                "injection_date": (parsed.get("meta", {}) or {}).get("injection_date", ""),
                "method": (parsed.get("meta", {}) or {}).get("method", ""),
                "run_id": "",
                "condition_id": "",
                "replicate": None,
                "job_method": "",
                "job_meta": {},
            }

            if job:
                out_payload["run_id"] = job.get("run_id", "")
                out_payload["condition_id"] = job.get("condition_id", "")
                out_payload["replicate"] = job.get("replicate", None)
                out_payload["job_method"] = job.get("method", "")
                out_payload["job_meta"] = job.get("meta", {}) or {}

            out_path = build_output_path(SHARED_OUT_DIR, run_dir)
            atomic_write_json(out_path, out_payload)

            print(f"[export] {run_dir.name} -> {out_path}")

            processed.add(norm_id(run_dir))
            save_processed_db(processed)

        except Exception as e:
            print(f"[error] {type(e).__name__}: {e}")
        
        time.sleep(POLL_SECONDS)


if __name__ == "__main__":
    main()