"""Explain relay omissions from observed inputs, native voter decisions and copies."""
import argparse
import json
import re
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_imu_delivery import analyze
from gazebo.analyze_imu_queue_variants import trace_analysis


def transactions(lines):
    result=[]
    current=dict(inputs=[],copies=[],publication=None,voter=None)
    def finish():
        nonlocal current
        if current["inputs"] or current["voter"] or current["copies"] or current["publication"]:
            result.append(current)
        current=dict(inputs=[],copies=[],publication=None,voter=None)
    for line in lines:
        if "RELAY_TRACE," not in line:
            continue
        match=re.search(r"RELAY_TRACE,([IVCS]),([-0-9,]+)",line)
        assert match,line
        kind=match[1]
        values=list(map(int,match[2].rstrip(",").split(",")))
        if kind=="I":
            assert len(values)==9
            if current["voter"] is not None: finish()
            current["inputs"].append(dict(zip(("entry_us","observed_us","instance","generation_before",
                "generation_after","publication_us","sample_us","accel_dt_us","gyro_dt_us"),values)))
        elif kind=="V":
            assert len(values)==9
            if current["voter"] is not None: finish()
            current["voter"]=dict(zip(("entry_us","observed_us","accel_selected","gyro_selected",
                "accel_flags","gyro_flags","accel_previous","gyro_previous","cached_sample_us"),values))
        elif kind=="C":
            assert len(values)==6
            current["copies"].append(dict(zip(("entry_us","observed_us","instance","generation_before",
                "generation_after","sample_us"),values)))
        else:
            assert len(values)==4
            current["publication"]=dict(zip(("observed_us","sample_us","accel_dt_us","gyro_dt_us"),values))
            finish()
    finish()
    return result


def explain_omission(sample,groups):
    consumed=[g for g in groups if any(r["sample_us"]==sample for r in g["inputs"])]
    copied=[(g,c) for g in groups for c in g["copies"] if c["sample_us"]==sample
            and c["generation_after"]>c["generation_before"]]
    if len(consumed)==1:
        group=consumed[0]
        row=next(r for r in group["inputs"] if r["sample_us"]==sample)
        voter=group["voter"]
        age=row["entry_us"]-row["publication_us"]
        no_matching_publication=not group["publication"] or group["publication"]["sample_us"]!=sample
        if voter and no_matching_publication and age>40_000 and (
                voter["accel_selected"]<0 and voter["accel_flags"]&4 or
                voter["gyro_selected"]<0 and voter["gyro_flags"]&4):
            return dict(sample_us=sample,classification="native_timeout_rejection",packet_publication_age_us=age,
                input=row,voter=voter,relay_publication=group["publication"],bookkeeping_consumed_same_packet=bool(copied))
        return dict(sample_us=sample,classification="consumed_but_unexplained",packet_publication_age_us=age,transaction=group)
    if copied and not consumed:
        return dict(sample_us=sample,classification="bookkeeping_consumption",copies=[c for _,c in copied])
    return dict(sample_us=sample,classification="unexplained_or_outside_trace",matching_consumptions=len(consumed))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    log=analyze(args.capture,args.output)
    trace=trace_analysis(args.capture,args.output,trace_start_us=35_000_000,trace_end_us=75_000_000)
    lines=(args.capture/"px4.log").read_text().splitlines()
    groups=transactions(lines)
    delay_markers=[]
    for line in lines:
        match=re.search(r"RELAY_DELAY,([BE]),(\d+),(\d+)",line)
        if match:
            delay_markers.append(dict(stage=match[1],time_us=int(match[2]),generation=int(match[3])))
    assert not delay_markers or len(delay_markers)==2 and [r["stage"] for r in delay_markers]==["B","E"]
    assert groups
    missing=trace["sensor_relay"]["published_packet_stamps_not_consumed_by_ekf_us"]
    explanations=[explain_omission(sample,groups) for sample in missing]
    copies=[c for g in groups for c in g["copies"] if c["generation_after"]>c["generation_before"]]
    bad_voters=[g for g in groups if g["voter"] and
        (g["voter"]["accel_selected"]<0 or g["voter"]["gyro_selected"]<0)]
    result=dict(observational_only=not delay_markers,controlled_relay_delay_injected=bool(delay_markers),
        voter_behavior_changed=False,original_all_samples_gate_passed=trace["complete_ordered_4ms_delivery_in_trace"],
        relay_transactions=len(groups),omitted_published_packets=len(missing),explanations=explanations,
        consuming_bookkeeping_copies=copies,invalid_selection_transactions=bad_voters,
        injected_relay_delay_markers=delay_markers,
        native_timeout_rejection_observed=any(r["classification"]=="native_timeout_rejection" for r in explanations),
        candidate_promoted=False,clearance_pass_established=False,log_summary=log,
        limitations="Trace instrumentation changes timing. A diagnosed native rejection does not make the original all-samples gate pass or establish safe airborne recovery.")
    (args.output/"relay-analysis.json").write_text(json.dumps(result,indent=2)+"\n")
    (args.output/"relay-transactions.json").write_text(json.dumps(groups,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("log_summary","invalid_selection_transactions")},indent=2))


if __name__=="__main__":
    main()
