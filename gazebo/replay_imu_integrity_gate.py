"""Exercise the offline latched gate on actual EKF inputs and voter decisions."""
import argparse
import json
import re
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.imu_integrity_monitor import ImuIntegrityMonitor


def replay(path):
    monitor=ImuIntegrityMonitor()
    packets=votes=0
    first_closed=None
    last_closed=False
    for line in path.read_text().splitlines():
        ekf=re.search(r"IMU_TRACE,E,([0-9,]+)",line)
        voter=re.search(r"RELAY_TRACE,V,([-0-9,]+)",line)
        if ekf:
            now,generation,previous,sample,accel,gyro=map(int,ekf[1].rstrip(",").split(","))
            if not 35_000_000<=sample<=75_000_000: continue
            monitor.packet(sample,gyro,accel)
            packets+=1
            event=dict(kind="estimator_input",observed_us=now,sample_us=sample)
        elif voter:
            entry,now,a,g,af,gf,ap,gp,sample=map(int,voter[1].rstrip(",").split(","))
            monitor.voter(now,a,g,af,gf)
            votes+=1
            event=dict(kind="voter",observed_us=now,sample_us=sample)
        else:
            continue
        if not monitor.continue_allowed and first_closed is None:
            first_closed=event
        assert not last_closed or not monitor.continue_allowed
        last_closed=not monitor.continue_allowed
    assert packets
    return dict(offline_only=True,connected_to_flight_controller=False,packet_records=packets,voter_records=votes,
        continue_allowed=monitor.continue_allowed,first_closed=first_closed,faults=monitor.faults,
        fault_latched_through_remaining_record=first_closed is not None and not monitor.continue_allowed,
        qualification="Packet continuity and available native voter decisions only; no wall-clock silence watchdog, pose validity, clearance, landing command or airborne recovery is tested.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    captures={
        "observational_clean":Path("output/gazebo/imu-relay-trace-capture-2026-11-29/ordered64/px4.log"),
        "timeout_reproduction":Path("output/gazebo/imu-relay-delay-capture-2026-11-29/ordered64/px4.log"),
        "preserved_original_omission":Path("output/gazebo/imu-repeated-pauses-candidate-tail-2026-11-29/ordered64/px4.log")}
    result={name:replay(path) for name,path in captures.items()}
    assert result["observational_clean"]["continue_allowed"]
    assert not result["timeout_reproduction"]["continue_allowed"]
    assert not result["preserved_original_omission"]["continue_allowed"]
    (args.output/"gate-replay.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
