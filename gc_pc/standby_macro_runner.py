import json
import sys
import traceback
from pathlib import Path
from datetime import datetime

from pychemstation.control.controllers import CommunicationController

DEFAULT_COMMAND_PATH = r"C:\Program Files (x86)\Agilent Technologies\ChemStation\CORE"

def send_macro(macro_name: str = "RunStandby") -> None:
    cc = CommunicationController(comm_dir=DEFAULT_COMMAND_PATH)
    cc.send(macro_name)

def main(argv: list[str]) -> int:
    job_path = argv[1] if len(argv) >= 2 else None

    macro_name = "RunStandby"
    if job_path:
        p = Path(job_path)
        try:
            job = json.loads(p.read_text(encoding="utf-8"))
            # allow override from json if you ever add it
            macro_name = job.get("macro", macro_name)
        except Exception:
            print(f"[{datetime.now().isoformat(timespec='seconds')}] "
                  f"[macro-runner] Warning: failed to parse job json: {job_path}", flush=True)

    print(f"[{datetime.now().isoformat(timespec='seconds')}] "
          f"[macro-runner] Sending macro: {macro_name}", flush=True)
    send_macro(macro_name)
    print(f"[{datetime.now().isoformat(timespec='seconds')}] "
          f"[macro-runner] Done.", flush=True)
    return 0

if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv))
    except Exception as e:
        print(f"[macro-runner] ERROR: {e!r}", flush=True)
        traceback.print_exc()
        raise
