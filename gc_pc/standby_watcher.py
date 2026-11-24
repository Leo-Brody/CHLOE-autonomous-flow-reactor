import json
import time
import subprocess
import sys
from pathlib import Path
from datetime import datetime

#Make sure to intiate Chemstation (online) by first runningmacro hplc_talk.mac
# macro hplc_talk.mac
# HPLCTalk_Run

#Job Files scripted shared between the two PCs
MACRO_RUNNER = Path(__file__).resolve().with_name("standby_macro_runner.py")  # standby_watcher.py
WATCH_DIR = Path(r"\\192.168.253.1\Standby Triggers")
ARCHIVE_DIR = WATCH_DIR / "_archive"
ERROR_DIR = WATCH_DIR / "_error"

POLL_S = 0.5 #How often to check for new job files

def safe_load_json(path: Path, retries: int = 10, delay_s: float = 0.2) -> dict:
    """Try reading/parsing JSON with a few retries in case the file is mid-sync"""
    last_err = None
    for _ in range(retries):
        try:
            txt = path.read_text(encoding="utf-8")
            return json.loads(txt)
        except Exception as e:
            last_err = e
            time.sleep(delay_s)
    raise last_err

def handle_job(job_path: Path):
    job = safe_load_json(job_path)

    # Expected standby job format (from reactor-side drop_gc_standby_trigger):
    # {
    #   "command": "GC_STANDBY",
    #   "run_id": "...",
    #   "reason": "...",
    #   "meta": {...},
    #   "created_local": "YYYY-MM-DDTHH:MM:SS",
    #   "macro": "RunStandby"   # optional override
    # }
    cmd = (job.get("command") or "").strip()
    run_id = job.get("run_id") or job_path.stem
    reason = job.get("reason") or ""
    # Backward/typo-tolerant: accept either key spelling
    created_local = job.get("created_local") or job.get("created_local:") or ""
    meta = job.get("meta") if isinstance(job.get("meta"), dict) else {}
    macro = job.get("macro") or "RunStandby"

    # Optional: skip non-standby jobs if something else lands in this folder
    if cmd.upper() not in ("GC_STANDBY", "GCSTANDBY", "STANDBY"):
        print(
            f"[{datetime.now().isoformat(timespec='seconds')}] "
            f"SKIP: {job_path.name} (command={cmd!r})",
            flush=True,
        )
        return

    print(
        f"[{datetime.now().isoformat(timespec='seconds')}] "
        f"JOB: cmd={cmd} run_id={run_id} created_local={created_local!r} reason={reason!r} "
        f"macro={macro!r} meta={meta}",
        flush=True
    )

    # If the macro runner supports macro override, pass it via the job file (job['macro']).
    # We ensure it's present so runner can consume it if implemented.
    if isinstance(job, dict) and "macro" not in job:
        try:
            # Write back macro field atomically (best-effort). If this fails, continue anyway.
            tmp = job_path.with_suffix(job_path.suffix + ".tmp")
            job2 = dict(job)
            job2["macro"] = macro
            tmp.write_text(json.dumps(job2, indent=2), encoding="utf-8")
            tmp.replace(job_path)
        except Exception:
            pass

    result = subprocess.run(
        [sys.executable, str(MACRO_RUNNER), str(job_path)],
        capture_output=True,
        text=True
    )

    print(result.stdout, end="", flush=True)
    if result.returncode != 0:
        print(result.stderr, end="", flush=True)
        raise RuntimeError(f"Macro runner failed with code {result.returncode}")

    # Archive to prevent re-run
    ARCHIVE_DIR.mkdir(parents=True, exist_ok=True)
    dest = ARCHIVE_DIR / job_path.name
    job_path.replace(dest)
    print(f"Archived -> {dest}", flush=True)

def main():
    print(f"Watching: {WATCH_DIR}", flush=True)
    ARCHIVE_DIR.mkdir(exist_ok=True)
    ERROR_DIR.mkdir(exist_ok=True)

    seen = set()

    while True:
        #Only pick up finalized .json not .tmp
        for p in WATCH_DIR.glob("*.json"):
            #Skip temp/in-progress files
            if p.name.lower().endswith(".tmp"):
                continue
            if p.name in seen:
                continue
            try:
                handle_job(p)
                seen.add(p.name)
            except Exception as e:
                print(f"[ERROR] Failed Processing {p}: {e}", flush=True)
                dest = ERROR_DIR / p.name
                try:
                    p.replace(dest)
                except Exception:
                    pass
        time.sleep(POLL_S)

if __name__ == "__main__":
    main()
