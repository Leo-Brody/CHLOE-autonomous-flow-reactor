import subprocess

subprocess.Popen(["python", "jobs_watcher.py"])
subprocess.Popen(["python", "gc_data_processing.py"])
subprocess.Popen(["python", "standby_watcher.py"])