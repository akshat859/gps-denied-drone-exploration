"""Independently prove native synchronization and age preservation from ULog."""
import argparse
from bisect import bisect_right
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
    inputs=[capture/"flight.ulg",capture/"wire-sends.json",capture/"capture-events.json",
        capture/"peer-clock.jsonl",args.run/"declared-protocol.json"]
    hashes={str(p):sha(p) for p in inputs}
    wire=json.loads((capture/"wire-sends.json").read_text())
    events=json.loads((capture/"capture-events.json").read_text())
    protocol=json.loads((args.run/"declared-protocol.json").read_text())
    with TemporaryDirectory(prefix="inspection-synced-odometry-") as temp:
        local=Path(temp)/"flight.ulg"
        shutil.copyfile(capture/"flight.ulg",local)
        log=ULog(str(local),["vehicle_visual_odometry","timesync_status","vehicle_status"])
    checks={}
    def check(name,value): checks[name]=bool(value)
    check("capture_completed",events["completed"] and events["ground_only"])
    check("no_arming_or_offboard_commands",wire["arming_commands_sent"]==wire["offboard_commands_sent"]==0)
    status=log.get_dataset("vehicle_status").data
    check("native_never_armed",not any(status["arming_state"]==2) and wire["unarmed_heartbeats"]>=5)
    check("no_native_ulog_dropouts",not log.dropouts)
    check("no_clock_reader_errors",not wire["clock_reader_errors"])
    check("native_rules_unchanged",protocol["native_convergence_samples_unchanged"]==500 and protocol["native_max_rtt_us_unchanged"]==10000)
    replies=wire["timesync_replies"]
    reply_times={r["remote_response_ns"]//1000 for r in replies}
    check("real_observed_remote_clock",bool(replies) and all(r["remote_response_ns"]==r["clock_sim_ns"]+protocol["remote_epoch_ns"]
        and 0<=r["clock_sim_ns"]-r["native_origin_ns"]<=8_000_000
        and 0<=r["host_ns"]-r["clock_observed_host_ns"]<=100_000_000 for r in replies))
    ts=log.get_dataset("timesync_status").data
    sync=[dict(timestamp=int(t),remote=int(remote),offset=int(offset),observed=int(observed),rtt=int(rtt))
        for t,remote,offset,observed,rtt in zip(ts["timestamp"],ts["remote_timestamp"],ts["estimated_offset"],ts["observed_offset"],ts["round_trip_time"],strict=True)
        if int(remote) in reply_times]
    check("native_timesync_status_observed",len(sync)>=500)
    epoch=protocol["remote_epoch_ns"]//1000
    accepted=[r for r in sync if r["rtt"]<10000 and abs(r["observed"]+epoch)<=8000]
    probes={r["index"]:r for r in wire["synthetic_timestamp_probes"]}
    odometry=log.get_dataset("vehicle_visual_odometry").data
    matched={}
    for i,value in enumerate(odometry["position[0]"]):
        index=round(float(value)*10000)-1
        if index not in probes: continue
        sent=probes[index]
        if abs(float(value)-sent["position_x"])>=1e-7 or index in matched:
            raise RuntimeError("ambiguous or duplicate probe tag")
        publication=int(odometry["timestamp"][i])
        sample=int(odometry["timestamp_sample"][i])
        earlier=[r for r in sync if r["timestamp"]<=publication]
        offset=earlier[-1]["offset"] if earlier else None
        matched[index]=dict(**sent,native_publication_us=publication,native_sample_us=sample,
            actual_age_us=publication-sample,
            acquisition_conversion_error_us=sample-sent["expected_native_acquisition_us"],
            native_estimated_offset_us=offset,
            status_conversion_residual_us=sample-sent["input_sample_us"]-offset if offset is not None else None,
            native_accepted_sync_samples_before_probe=sum(r["timestamp"]<=publication for r in accepted))
    # Planned loss halfway through the probe window halves available evidence;
    # every sent packet must still match and all time bounds remain identical.
    minimum_probes=30 if wire["case"]=="clean" else 15
    minimum_per_age=10 if wire["case"]=="clean" else 5
    check("every_sent_probe_matched",len(probes)>=minimum_probes and set(matched)==set(probes))
    check("native_converged_before_every_probe",bool(matched) and all(r["native_accepted_sync_samples_before_probe"]>=500 for r in matched.values()))
    check("actual_measurement_time_preserved",bool(matched) and all(abs(r["acquisition_conversion_error_us"])<=8000 for r in matched.values()))
    check("native_clock_conversion_matches_status",bool(matched) and all(r["status_conversion_residual_us"] is not None and abs(r["status_conversion_residual_us"])<=4000 for r in matched.values()))
    check("no_future_native_measurements",bool(matched) and all(r["actual_age_us"]>=0 for r in matched.values()))
    check("same_acquisition_timestamp_sent",bool(probes) and all(r["input_sample_us"]==r["expected_native_acquisition_us"]+epoch for r in probes.values()))
    groups={}
    for age in (0,40000,80000):
        rows=[r for r in matched.values() if r["declared_age_us"]==age]
        check(f"enough_{age}us_probes",len(rows)>=minimum_per_age)
        groups[str(age)]=dict(count=len(rows),minimum_native_age_us=min((r["actual_age_us"] for r in rows),default=None),
            maximum_native_age_us=max((r["actual_age_us"] for r in rows),default=None),
            maximum_abs_conversion_error_us=max((abs(r["acquisition_conversion_error_us"]) for r in rows),default=None))
        if age: check(f"aged_{age}us_not_relabelled_fresh",bool(rows) and all(r["actual_age_us"]>=age-8000 for r in rows))
    fault=wire["first_fault"]
    clocks=[json.loads(line) for line in (capture/"peer-clock.jsonl").read_text().splitlines()]
    if wire["case"]=="clean":
        check("clean_guard_stays_available",wire["guard_state"]=="PROBING" and fault is None)
    else:
        injection=wire["injection"]
        check("declared_clock_loss_latches",fault is not None and fault["reason"]=="clock_silence" and wire["guard_state"]=="LATCHED" and injection is not None)
        if fault and injection:
            gap=fault["host_ns"]-injection["last_clock_observation_host_ns"]
            check("silence_watchdog_within_270ms",250_000_000<gap<=270_000_000)
            check("no_probe_after_latch",all(r["send_host_ns"]<=fault["host_ns"] for r in probes.values()))
            check("no_sync_reply_after_latch",all(r["host_ns"]<=fault["host_ns"] for r in replies))
            check("healthy_clock_recovers_without_unlatching",sum(not r["suppressed"] and r["host_ns"]>injection["end_host_ns"] for r in clocks)>=50 and wire["guard_state"]=="LATCHED")
    check("inputs_unchanged",all(sha(Path(p))==h for p,h in hashes.items()))
    result=dict(unarmed_timestamp_qualification_passed=all(checks.values()),checks=checks,
        failed_checks=[k for k,v in checks.items() if not v],case=wire["case"],sent=len(probes),matched=len(matched),
        native_status_count=len(sync),native_eligible_low_rtt_status_count=len(accepted),groups=groups,
        declared_minimum_probes=minimum_probes,declared_minimum_per_age=minimum_per_age,
        maximum_abs_conversion_error_us=max((abs(r["acquisition_conversion_error_us"]) for r in matched.values()),default=None),
        native_offset_range_us=[min((r["offset"] for r in sync),default=None),max((r["offset"] for r in sync),default=None)],
        first_fault=fault,flight_qualified=False,coverage_flight=False,hardware_validated=False,
        native_convergence_proven_live=False,input_hashes=hashes,
        limitations="Native convergence is verified retrospectively from its status and converted probes. This unarmed prototype is not connected to airborne route/arming gates. Clock rewind, peer restart and stale/future rejection have unit coverage; the clock-silence case alone is the live injected fault.")
    (args.output/"matched-packets.json").write_text(json.dumps(list(matched.values()),indent=2)+"\n")
    (args.output/"qualification.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__": main()
