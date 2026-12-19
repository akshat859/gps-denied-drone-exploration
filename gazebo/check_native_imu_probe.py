"""Compare actual PX4 IMU buffering for regular, oversized and split hover inputs."""
import argparse
import csv
import hashlib
import io
import json
import subprocess
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    rows=[]
    for gap in (4000,24000,28000,36000,40000):
        for phase in (500,501,502):
            for split in (False,True):
                name=f"gap-{gap}-phase-{phase}-{'split' if split else 'original'}"
                result=subprocess.run([str(args.binary.resolve()),str(phase),str(gap),"split" if split else "original"],
                                      capture_output=True,text=True,check=True)
                (args.output/f"{name}.csv").write_text(result.stdout)
                values=list(csv.DictReader(io.StringIO(result.stdout)))
                assert values
                peak=max(values,key=lambda r:abs(float(r["level_gravity_step_m_s"])))
                dt=float(peak["buffer_dt_s"])
                delta=float(peak["buffer_delta_z_m_s"])
                step=float(peak["level_gravity_step_m_s"])
                assert all(.005-1e-7<=float(r["buffer_dt_s"])<=.020+1e-7 for r in values)
                if split or gap==4000:
                    assert abs(step)<1e-6
                else:
                    assert step<-.03 and abs(dt-.02)<1e-7
                rows.append(dict(gap_us=gap,input_phase=phase,uniformly_split=split,
                                 largest_level_gravity_step_m_s=step,peak_buffer_dt_s=dt,
                                 peak_buffer_delta_z_m_s=delta,
                                 implied_original_integration_us=-delta/9.80665*1e6,
                                 final_input_time_us=int(values[-1]["input_time_us"])))
    for gap in (4000,24000,28000,36000,40000):
        for phase in (500,501,502):
            pair=[r for r in rows if r["gap_us"]==gap and r["input_phase"]==phase]
            assert pair[0]["final_input_time_us"]==pair[1]["final_input_time_us"]
    result=dict(passed=True,offline_only=True,native_installed_estimator_interface=True,
                cases=len(rows),binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(),
                installed_estimator_clamp_unchanged=True,originals_and_splits_cover_equal_elapsed_time=True,
                largest_original_level_gravity_step_m_s=min(r["largest_level_gravity_step_m_s"] for r in rows if not r["uniformly_split"]),
                largest_split_absolute_step_m_s=max(abs(r["largest_level_gravity_step_m_s"]) for r in rows if r["uniformly_split"]),
                limitations="Synthetic zero-rotation constant-acceleration hover. Tests native buffering/downsampling/clamping and level gravity balance; does not run full EKF fusion, controller or vehicle dynamics. Uniform splitting assumes constant input within each packet and is not a promoted flight fix.",
                rows=rows)
    (args.output/"summary.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k!="rows"},indent=2))


if __name__=="__main__":
    main()
