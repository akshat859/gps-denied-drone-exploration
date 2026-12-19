"""Compare consumed raw samples, integrated packets and actual EKF IMU inputs."""
import argparse
import csv
import hashlib
import json
import re
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_imu_delivery import analyze, json_lines, stamp_us


def status_counts(record):
    result={}
    for key in ("accel data gap","gyro data gap","IMU message missed"):
        found=re.findall(re.escape(key)+r": (\d+) events",record["stdout"])
        if found:
            assert len(found)==1
            result[key]=int(found[0])
    return result


def trace_analysis(capture,output,*,trace_start_us=35_000_000,trace_end_us=50_000_000):
    groups={k:[] for k in "AGEP"}
    malformed=[]
    for line in (capture/"px4.log").read_text().splitlines():
        if "IMU_TRACE," not in line:
            continue
        match=re.search(r"IMU_TRACE,([AGEP]),([0-9,]+)",line)
        assert match,line
        kind=match[1]
        values=list(map(int,match[2].rstrip(",").split(",")))
        expected=4 if kind=="P" else 6 if kind=="E" else 5
        if len(values)!=expected:
            malformed.append(line)
            continue
        if kind in "AG":
            now,generation,previous_generation,sample,previous_sample=values
            row=dict(receipt_us=now,sample_us=sample,generation=generation,
                     previous_generation=previous_generation,generation_increment=generation-previous_generation,
                     previous_sample_us=previous_sample,sample_interval_us=sample-previous_sample)
        elif kind=="E":
            now,generation,previous_generation,sample,accel,gyro=values
            row=dict(receipt_us=now,sample_us=sample,generation=generation,
                     previous_generation=previous_generation,generation_increment=generation-previous_generation,
                     accel_dt_us=accel,gyro_dt_us=gyro)
        else:
            now,sample,accel,gyro=values
            row=dict(receipt_us=now,sample_us=sample,accel_dt_us=accel,gyro_dt_us=gyro)
        if trace_start_us<=row["sample_us"]<=trace_end_us:
            groups[kind].append(row)
    assert not malformed and all(groups.values()),malformed[:2]
    source=[stamp_us(row["header"]["stamp"]) for row in json_lines(capture/"gazebo-imu.log")]
    expected=[t for t in source if trace_start_us<=t<=trace_end_us]
    assert len(expected)==(trace_end_us-trace_start_us)//4000+1
    assert all(b-a==4000 for a,b in zip(expected,expected[1:]))
    details={}
    for kind,rows in groups.items():
        with (output/f"trace-{kind}.csv").open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        stamps=[r["sample_us"] for r in rows]
        missing=sorted(set(expected)-set(stamps))
        repeated=len(stamps)-len(set(stamps))
        nonpositive=sum(b<=a for a,b in zip(stamps,stamps[1:]))
        generation_gaps=[r for r in rows if r.get("generation_increment",1)!=1]
        oversized=[r for r in rows if max(r.get("accel_dt_us",0),r.get("gyro_dt_us",0))>20_000]
        residuals=[]
        if kind in "PE":
            residuals=[dict(sample_us=b["sample_us"],timestamp_interval_us=b["sample_us"]-a["sample_us"],
                accel_uncovered_us=b["sample_us"]-a["sample_us"]-b["accel_dt_us"],
                gyro_uncovered_us=b["sample_us"]-a["sample_us"]-b["gyro_dt_us"])
                for a,b in zip(rows,rows[1:]) if b["sample_us"]-a["sample_us"]!=b["accel_dt_us"]
                or b["sample_us"]-a["sample_us"]!=b["gyro_dt_us"]]
        details[kind]=dict(records=len(rows),missing_source_measurements=len(missing),
            missing_source_stamps_us=missing,duplicate_timestamps=repeated,nonpositive_sample_order=nonpositive,
            maximum_sample_interval_us=max(b-a for a,b in zip(stamps,stamps[1:])),
            generation_gap_events=len(generation_gaps),generation_gaps=generation_gaps,
            skipped_generations=sum(max(0,r["generation_increment"]-1) for r in generation_gaps),
            oversized_packets=len(oversized),oversized=oversized,
            maximum_accel_dt_us=max((r.get("accel_dt_us",0) for r in rows)),
            maximum_gyro_dt_us=max((r.get("gyro_dt_us",0) for r in rows)),
            maximum_receipt_minus_measurement_us=max(r["receipt_us"]-r["sample_us"] for r in rows),
            packet_interval_integral_mismatches=residuals,
            source_count_interpretation="Missing timestamps mean omitted consumed source samples for A/G; for P/E they can also mean bundling into longer packets, not loss. Check packet durations, interval residuals and P-to-E correspondence.")
    events=json.loads((capture/"capture-events.json").read_text())
    snapshots=[]
    for record in events["status_snapshots"]:
        assert record["returncode"]==0
        snapshots.append(dict(label=record["label"],module=record["module"],
            last_attitude_sim_ms=record["last_attitude_sim_ms"],counters=status_counts(record)))
    complete=all(v["missing_source_measurements"]==0 and v["duplicate_timestamps"]==0
                 and v["nonpositive_sample_order"]==0 and v["generation_gap_events"]==0
                 and v["oversized_packets"]==0 and not v["packet_interval_integral_mismatches"]
                 for v in details.values())
    published={r["sample_us"]:r for r in groups["P"]}
    consumed={r["sample_us"]:r for r in groups["E"]}
    relay=dict(published_packet_stamps_not_consumed_by_ekf_us=sorted(set(published)-set(consumed)),
               ekf_packet_stamps_not_in_publisher_trace_us=sorted(set(consumed)-set(published)),
               corresponding_duration_mismatches=[t for t in set(published)&set(consumed)
                   if any(published[t][k]!=consumed[t][k] for k in ("accel_dt_us","gyro_dt_us"))])
    assert not relay["ekf_packet_stamps_not_in_publisher_trace_us"]
    assert not relay["corresponding_duration_mismatches"]
    result=dict(trace_window_start_us=trace_start_us,trace_window_end_us=trace_end_us,
        expected_source_measurements=len(expected),trace=details,status_snapshots=snapshots,
        sensor_relay=relay,
        complete_ordered_4ms_delivery_in_trace=complete,
        limitations="Unarmed fixed-room input; no proof of arbitrary motion, full-flight clearance, unlimited pause tolerance or hardware readiness. Exact subscriber traces distinguish estimator consumption from ULog omissions.")
    (output/"subscriber-traces.json").write_text(json.dumps(result,indent=2)+"\n")
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    result={}
    for root in sorted(args.captures.iterdir()):
        if not root.is_dir():
            continue
        capture=root/"stall-120ms"
        out=args.output/root.name
        base=analyze(capture,out)
        traces=trace_analysis(capture,out)
        result[root.name]=dict(capture_analysis=base,subscriber_analysis=traces)
        print(json.dumps(dict(variant=root.name,complete_ordered_4ms_delivery=traces["complete_ordered_4ms_delivery_in_trace"],
            streams={k:{n:v[n] for n in ("records","missing_source_measurements","generation_gap_events","oversized_packets","maximum_accel_dt_us")} for k,v in traces["trace"].items()})),flush=True)
    assert set(result)=={"trace8","queue64","ordered64"}
    (args.output/"comparison.json").write_text(json.dumps(result,indent=2)+"\n")


if __name__=="__main__":
    main()
