import json
import sys
import traceback
from pathlib import Path
from datetime import datetime

from pychemstation.control.controllers import CommunicationController

DEFAULT_COMMAND_PATH = r"C:\Program Files (x86)\Agilent Technologies\ChemStation\CORE"
LAST_JOB_STATE = Path(r"C:\\Scripts\\GC_Watcher\\last_gc_job.json")

def send_macro(macro_name: str = "RunAutoGCSequence") -> None:
    cc = CommunicationController(comm_dir=DEFAULT_COMMAND_PATH)
    cc.send(macro_name)

def atomic_write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)

def main(argv: list[str]) -> int:
    job_path = argv[1] if len(argv) >= 2 else None

    macro_name = "RunAutoGCSequence"
    if job_path:
        p = Path(job_path)
        try:
            raw_text = p.read_text(encoding="utf-8")
            print(f"[{datetime.now().isoformat(timespec='seconds')}]"
                  f"[macro-runner] Loaded job JSON form: {p}", flush=True)
            job = json.loads(p.read_text(encoding="utf-8"))
            print(f"[{datetime.now().isoformat(timespec='seconds')}]"
                  f"[macro-runner] Parsed job payload: {p}", flush=True)
            
            # allow override from json if you ever add it
            macro_name = job.get("macro", macro_name)

            state_payload = {
                "job_path": str(p),
                "run_id": job.get("run_id", ""),
                "condition_id": job.get("condition_id", ""),
                "replicate": job.get("replicate", None),
                "method": job.get("method", ""),
                "command": job.get("command", ""),
                "meta": job.get("meta", {}) or {},
                "T_C": (job.get("meta", {}) or {}).get("T_C", ""),
                "flows": (job.get("meta", {}) or {}).get("flows", {}),
                "sent_local": datetime.now().isoformat(timespec="seconds"),
            }
            print(f"[{datetime.now().isoformat(timespec='seconds')}]"
                  f"[macro-runner] Writing LAST_JOB_STATE: {state_payload}", flush=True)
            
            atomic_write_json(LAST_JOB_STATE, state_payload)
            
        except Exception as e:
            print(f"[{datetime.now().isoformat(timespec='seconds')}] "
                  f"[macro-runner] ERROR: failed to process job json: {job_path}", flush=True)
            print(f"[{datetime.now().isoformat(timespec='seconds')}] "
                  f"[macro-runner] ERROR details: {e!r}", flush=True)
            traceback.print_exc()
            raise

    print(f"[{datetime.now().isoformat(timespec='seconds')}] "
          f"[macro-runner] Sending macro: {macro_name}", flush=True)
    try:
        send_macro(macro_name)
        print(f"[{datetime.now().isoformat(timespec='seconds')}] "
              f"[macro-runner] Macro send completed.", flush=True)
    except Exception as e:
               print(f"[{datetime.now().isoformat(timespec='seconds')}] "
                     f"[macro-runner] ERROR sending macro {macro_name}: {e!r}", flush=True)
               traceback.print_exc()
               raise
    print(f"[{datetime.now().isoformat(timespec='seconds')}] "
          f"[macro-runner] Done: {macro_name}", flush=True)
    
if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv))
    except Exception as e:
        print(f"[macro-runner] ERROR: {e!r}", flush=True)
        traceback.print_exc()
        raise
