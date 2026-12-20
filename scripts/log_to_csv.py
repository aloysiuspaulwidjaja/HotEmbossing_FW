import glob
import os
import re

LOG_DIR = "logs"
HEADER = "time_s,platen,state,cycle,temp_C,setpoint_C,pwm_pct,top_mV,bot_mV\n"
ROW_PATTERN = re.compile(r"^\d+\.\d+,")

log_files = sorted(glob.glob(os.path.join(LOG_DIR, "*.log")))

if not log_files:
    print(f"No .log files found in '{LOG_DIR}/'.")
else:
    for log_path in log_files:
        csv_path = os.path.splitext(log_path)[0] + ".csv"
        rows = 0
        with open(log_path, "r", encoding="utf-8", errors="ignore") as fin, \
             open(csv_path, "w", encoding="utf-8", newline="") as fout:
            fout.write(HEADER)
            for line in fin:
                clean = line.strip()
                if ROW_PATTERN.match(clean) and len(clean.split(",")) == 9:
                    fout.write(clean + "\n")
                    rows += 1
        print(f"Converted {os.path.basename(log_path)} -> {os.path.basename(csv_path)} ({rows} rows)")