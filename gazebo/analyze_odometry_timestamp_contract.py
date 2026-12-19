"""Match unarmed synthetic wire probes to native ULog timestamps by packet tag."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    from pyulog import ULog
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(Path(__file__),args.output/Path(__file__).name)
    capture=args.run/"capture"
    inputs=[capture/"flight.ulg",capture/"wire-sends.json",capture/"capture-events.json",args.run/"declared-protocol.json"]
    hashes={str(p):sha(p) for p in inputs}
    wire=json.loads((capture/"wire-sends.json").read_text())
    events=json.loads((capture/"capture-events.json").read_text())
    assert events["completed"] and events["ground_only"] and events["arming_commands_sent"]==0
    assert wire["arming_commands_sent"]==wire["offboard_commands_sent"]==wire["timesync_responses_sent"]==0
    assert wire["unarmed_heartbeats"]>=5
    with TemporaryDirectory(prefix="inspection-odometry-timestamp-") as temp:
        local=Path(temp)/"flight.ulg"
        shutil.copyfile(capture/"flight.ulg",local)
        log=ULog(str(local),["vehicle_visual_odometry","vehicle_status","timesync_status"])
    status=log.get_dataset("vehicle_status").data
    assert not any(status["arming_state"]==2)
    odometry=log.get_dataset("vehicle_visual_odometry").data
    probes={r["index"]:r for r in wire["synthetic_timestamp_probes"]}
    assert len(probes)>=30
    matched={}
    for i,value in enumerate(odometry["position[0]"]):
        index=round(float(value)*10000)-1
        if index not in probes: continue
        sent=probes[index]
        assert abs(float(value)-sent["position_x"])<1e-7 and index not in matched
        received=int(odometry["timestamp"][i])
        sample=int(odometry["timestamp_sample"][i])
        matched[index]=dict(**sent,native_publication_us=received,native_sample_us=sample,
            wire_to_native_sample_change_us=sample-sent["input_sample_us"],
            native_publication_minus_sample_us=received-sample,
            native_publication_minus_wire_sample_us=received-sent["input_sample_us"])
    assert set(matched)==set(probes)
    groups={}
    for age in (0,40000,80000):
        rows=[r for r in matched.values() if r["declared_age_us"]==age]
        assert len(rows)>=10
        groups[str(age)]=dict(count=len(rows),preserved_input_timestamp=sum(r["native_sample_us"]==r["input_sample_us"] for r in rows),
            sample_equal_publication=sum(r["native_sample_us"]==r["native_publication_us"] for r in rows),
            minimum_sample_replacement_us=min(r["wire_to_native_sample_change_us"] for r in rows),
            maximum_sample_replacement_us=max(r["wire_to_native_sample_change_us"] for r in rows))
    reproduced=all(r["native_sample_us"]==r["native_publication_us"] for r in matched.values()) and all(
        r["wire_to_native_sample_change_us"]>=r["declared_age_us"] for r in matched.values() if r["declared_age_us"])
    assert all(sha(Path(p))==h for p,h in hashes.items())
    report=dict(simulation_only=True,unarmed_only=True,synthetic_probe_not_lidar_accuracy=True,
        sent=len(probes),matched=len(matched),groups=groups,timesync_requests_received=wire["timesync_requests_received"],
        timesync_responses_sent=0,arming_commands_sent=0,offboard_commands_sent=0,
        receive_time_fallback_reproduced=reproduced,measurement_timestamp_contract_passed=all(
            r["native_sample_us"]==r["input_sample_us"] for r in matched.values()),
        flight_qualified=False,coverage_flight=False,original_scores_changed=False,input_hashes=hashes,
        interpretation="This test reproduces a receiver fallback, not a passing measurement-time contract. The wire inputs are synthetic tagged ground probes, not reconstructed LiDAR packets. Existing flight source supplies acquisition time, but actual per-packet acquisition ages cannot be recovered exactly without a recorded outgoing feed.")
    (args.output/"matched-packets.json").write_text(json.dumps(list(matched.values()),indent=2)+"\n")
    (args.output/"timestamp-contract.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))


if __name__=="__main__": main()
