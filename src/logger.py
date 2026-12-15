import csv, os, time

class CsvLogger:
    """Satu baris per percobaan, termasuk yang GAGAL."""
    FIELDS = ["session", "t_wall", "trial", "belt_speed", "true_color", "pred_color",
              "bin_color", "picked", "placed_ok", "missed", "pos_err_mm", "pos_dx_mm", "pos_dy_mm",
              "cycle_time_s", "failure_reason"]

    def __init__(self, directory, name):
        os.makedirs(directory, exist_ok=True)
        self.path = os.path.join(directory, f"{name}_{int(time.time())}.csv")
        with open(self.path, "w", newline="") as f:
            csv.DictWriter(f, self.FIELDS).writeheader()

    def log(self, **row):
        row.setdefault("t_wall", time.time())
        with open(self.path, "a", newline="") as f:
            csv.DictWriter(f, self.FIELDS, extrasaction="ignore").writerow(row)
