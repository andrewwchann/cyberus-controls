"""Transform gait angles and compute PWM columns from a CSV."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

SCALE = 1000 / 240  # PWM/deg


def pwm_for_theta1(theta1: float, offset: float) -> float:
    # LEFT no transform
	# return (325.82 - theta1) * SCALE + 250 	# FL
	# return (325.82 - theta1) * SCALE + 70


	# RIGHT transformed
	return (214.18 - theta1) * SCALE + offset  # BR
	# return (214.18 - theta1) * SCALE + 590

def pwm_for_theta2(theta2: float, offset: float) -> float:
    # LEFT no transform
	# return (314.55 - theta2) * SCALE + 175


	# RIGHT transformed
	# return (225.45 - theta2) * SCALE + 340 # FR
    # return (225.45 - theta2) * SCALE + 775 # BR
    
    # return (225.45 - theta2) * SCALE + 455	#FR
    
	return (225.45 - theta2) * SCALE + offset # BR
 	# return (225.45 - theta2) * SCALE + 430 



def transform_theta(theta: float) -> float:
	transformed = -theta + 540
	if transformed > 360:
		transformed -= 360
	return transformed


def process_csv(csv_path: Path, output_path: Path, t1_offset: float, t2_offset: float) -> None:
	with csv_path.open(newline="", encoding="utf-8") as f:
		reader = csv.DictReader(f)
		rows = list(reader)
		fieldnames = reader.fieldnames

	if not fieldnames:
		raise ValueError(f"No header row found in {csv_path}")

	for name in ("t1_para", "t2_para"):
		if name not in fieldnames:
			raise ValueError(f"Expected column '{name}' in {csv_path}, got {fieldnames}")

	output_fields = list(fieldnames)
	for name in ("t1_transformed", "t2_transformed", "PWM_t1", "PWM_t2"):
		if name not in output_fields:
			output_fields.append(name)

	for row in rows:
		t1 = float(row["t1_para"])
		t2 = float(row["t2_para"])
		t1_transformed = transform_theta(t1)
		t2_transformed = transform_theta(t2)
		row["t1_transformed"] = f"{t1_transformed:.10g}"
		row["t2_transformed"] = f"{t2_transformed:.10g}"
		row["PWM_t1"] = f"{pwm_for_theta1(t1_transformed, t1_offset):.10g}"
		row["PWM_t2"] = f"{pwm_for_theta2(t2_transformed, t2_offset):.10g}"

	with output_path.open("w", newline="", encoding="utf-8") as f:
		writer = csv.DictWriter(f, fieldnames=output_fields, lineterminator="\n")
		writer.writeheader()
		writer.writerows(rows)


def main() -> None:
	default_path = Path(__file__).resolve().parent / "gait_optimization_output.csv"
	default_output = default_path.with_name("gait_optimization_output_pwm.csv")
	p = argparse.ArgumentParser(
		description="Transform t1_para/t2_para and compute PWM_t1/PWM_t2 into a new CSV."
	)
	p.add_argument(
		"csv",
		nargs="?",
		type=Path,
		default=default_path,
		help=f"CSV file (default: {default_path.name} next to this script)",
	)
	p.add_argument(
		"-o",
		"--output",
		type=Path,
		default=default_output,
		help=f"Output CSV (default: {default_output.name})",
	)
	p.add_argument(
		"--t1-offset",
		type=float,
		default=590.0,
		help="Offset added to PWM_t1 equation (default: 590.0)",
	)
	p.add_argument(
		"--t2-offset",
		type=float,
		default=430.0,
		help="Offset added to PWM_t2 equation (default: 430.0)",
	)
	args = p.parse_args()
	process_csv(args.csv.resolve(), args.output.resolve(), args.t1_offset, args.t2_offset)


if __name__ == "__main__":
	main()




