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
MACRO_RUNNER = Path(__file__).resolve().with_name("macro_runner.py")          # jobs_watcher.py
WATCH_DIR = Path(r"\\192.168.253.1\\Job Files")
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

    #Validation
    cmd = job.get("command")
    run_id = job.get("run_id")
    condition_id = job.get("condition_id")
    replicate = job.get("replicate")
    method = job.get("method")
    meta = job.get("meta", {})

    print(
        f"[{datetime.now().isoformat(timespec='seconds')}]"
        f"JOB: cmd={cmd} run_id={run_id} condition={condition_id} rep={replicate} method={method} meta={meta}",
        flush=True
    )

    result = subprocess.run(
        [sys.executable, str(MACRO_RUNNER), str(job_path)],
        capture_output=True,
        text=True
    )

    print(result.stdout, end="", flush=True)
    if result.returncode !=0:
        print(result.stderr, end="", flush=True)
        raise RuntimeError(f"Macro runner failed with code {result.returncode}")
    
    #Archive to prevent re-run
    ARCHIVE_DIR.mkdir(exist_ok=True)
    dest = ARCHIVE_DIR / job_path.name
    job_path.replace(dest)
    print(f"Archived -> {dest}",flush=True)

def main():
    print(f"Watching: {WATCH_DIR}", flush=True)
    ARCHIVE_DIR.mkdir(exist_ok=True)
    ERROR_DIR.mkdir(exist_ok=True)

    seen = set()

    while True:
        #Only pick up finalized .json not .tmp
        for p in WATCH_DIR.glob("*_RUNGC.json"):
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
