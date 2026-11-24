import subprocess
import sys
import threading
from datetime import datetime
from pathlib import Path

"""
main_launcher.py
================

Top-level launcher for a CHLOE run on the reactor PC. Starts two long-running
child processes and supervises them:

(1) The controller (CONTROLLER_SCRIPT): drives the reactor hardware, schedules GC
    triggers, waits for acknowledgements, and enters Shutdown Mode at the end of
    the run or on error.
(2) The ReportWatcher (WATCHER_SCRIPT): processes the GC JSONs returned by the GC
    PC, appends results to GC_results.csv, and writes the acknowledgement state
    file the controller waits on.

DESIGN NOTES
------------
- Both children's stdout and stderr are merged and streamed live to this console,
  each line prefixed with [Controller] or [Watcher].
- The same lines are written to one run-history file per run:
  LOG_DIR/run_history_<timestamp>.txt.
- The pipes are drained continuously by one thread per child. If draining
  stopped, a child would block on its next print().

STOPPING
--------
- The ReportWatcher runs until stopped, so this launcher does not exit on its own
  after the controller finishes. When the run is over and the last results are
  logged, press Ctrl+C.
- Ctrl+C terminates both children. During a run this does NOT run the
  controller's Shutdown Mode (see "Known limitations" in the README); use
  shutdown.flag to stop a run safely.
"""

# -----------------------------------------------------------------------------
# User-Configurable Paths
# -----------------------------------------------------------------------------

HERE = Path(__file__).resolve().parent   # reactor_pc/

# Controller to run. Must sit next to this launcher in reactor_pc/.
CONTROLLER_SCRIPT = HERE / "controller_fixed_conditions.py"
WATCHER_SCRIPT    = HERE / "report_watcher.py"

# Combined run-history logs: <repo>/run_logs/ (ignored by .gitignore).
LOG_DIR = HERE.parent / "run_logs"
LOG_DIR.mkdir(parents=True, exist_ok=True)

# -----------------------------------------------------------------------------
# Output Streaming Helper Function
# -----------------------------------------------------------------------------

def stream_output(proc, name, log_lines, log_file):
    """Relay one child's stdout to console + run-history log.

    CRITICAL: draining proc.stdout must NOT stop while the pipe is open. If this
    thread dies, the child's stdout pipe buffer fills and the child BLOCKS on its
    next print() — i.e. the controller would freeze mid-hold. Every sink below is
    therefore best-effort and individually guarded so a console or (network)
    log-file failure can never break the read loop."""
    file_ok = True
    for line in iter(proc.stdout.readline, ""):
        if not line:
            break
        stamped = f"[{name}] {line.rstrip()}"
        try:
            print(stamped, flush=True)
        except Exception:
            pass
        log_lines.append(stamped)
        if file_ok:
            try:
                log_file.write(stamped + "\n")
                log_file.flush()
            except Exception as e:
                file_ok = False
                try:
                    print(f"[Main] WARNING: run-history file logging for "
                          f"{name} disabled after write error: {e!r}. "
                          f"Console streaming and pipe draining continue.",
                          flush=True)
                except Exception:
                    pass
# -----------------------------------------------------------------------------
# Main Launcher and Process Supervisor
# -----------------------------------------------------------------------------

def main():
    """Launch the controller and watcher subprocesses, stream their outputs, and save a combined run-history log.
        It functions as follows:
        1. Start the controller subprocess.
        2. Start the watcher subprocess.
        3. Start one background output-stream thread for each child.
        4. Wait for both child processes to finish.
        5. If interrupted, terminate both children.
        6. Write final return codes and close the log cleanly.

        - stdout and stderr are merged for each subprocess so the log captures.
          everything in execution order from that child.
        - The watcher and controller are both treated as long-running peers.
        - If either process exits unexpectedly, the current code still waits on the
          other until shutdown/termination occurs."""
    log_lines = []

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOG_DIR / f"run_history_{ts}.txt"
    log_file = log_path.open("w", encoding="utf-8")

    #Launch child processes. text=True + bufsize=1 requests line-buffered text streaming, which helps the background stream threads relay output promptly.
    start_line = f"[Main] Run started at {datetime.now().isoformat(timespec='seconds')}"
    print(start_line, flush=True)
    log_file.write(start_line + "\n")
    log_file.flush()
    log_lines.append(start_line)

    controller_proc = subprocess.Popen(
        [sys.executable, str(CONTROLLER_SCRIPT)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )

    watcher_proc = subprocess.Popen(
        [sys.executable, str(WATCHER_SCRIPT)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )

    # One daemon thread per child keeps the subprocess pipes drained. Without this, output buffering could become confusing and the combined run log would not update in real time.
    t1 = threading.Thread(
        target=stream_output,
        args=(controller_proc, "Controller", log_lines, log_file),
        daemon=True,
    )
    t2 = threading.Thread(
        target=stream_output,
        args=(watcher_proc, "Watcher", log_lines, log_file),
        daemon=True,
    )

    t1.start()
    t2.start()

    # Wait for both child processes. In the normal case, the controller will eventually conclude and the watcher may also exit, otherwise this script will continue uninterrupted.
    try:
        controller_proc.wait()
        watcher_proc.wait()

    #Ctrl+C in the Main terminal should bring down the whole run cleanly.
    except KeyboardInterrupt:
        msg = "[Main] KeyboardInterrupt received — shutting down..."
        print(msg, flush=True)
        log_file.write(msg + "\n")
        log_file.flush()

    #Ensure child processes are not left orphaned. 
    finally:
        if controller_proc.poll() is None:
            controller_proc.terminate()

        if watcher_proc.poll() is None:
            watcher_proc.terminate()

        t1.join(timeout=2)
        t2.join(timeout=2)

        end_line = f"[Main] Run ended at {datetime.now().isoformat(timespec='seconds')}"
        print(end_line, flush=True)
        log_file.write(end_line + "\n")
        log_file.write(f"[Main] Controller return code: {controller_proc.poll()}\n")
        log_file.write(f"[Main] Watcher return code: {watcher_proc.poll()}\n")
        log_file.flush()
        log_file.close()

        print(f"[Main] Saved run log to: {log_path}", flush=True)


# -----------------------------------------------------------------------------
# Execution Block
# -----------------------------------------------------------------------------

if __name__ == "__main__":
    main()