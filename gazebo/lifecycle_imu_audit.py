"""Value-joined raw and integrated IMU audit for armed lifecycle recordings."""
import csv
import json
from collections import defaultdict

from gazebo.analyze_imu_delivery import float_key,stamp_us


def audit(log,run,output,start,end):
    lookup={name:defaultdict(list) for name in ("sensor_accel","sensor_gyro")}
    source=[]
    with (run/"gazebo-imu.log").open() as stream:
        for line in stream:
            message=json.loads(line)
            stamp=stamp_us(message["header"]["stamp"])
            source.append(stamp)
            for name,field in (("sensor_accel","linearAcceleration"),("sensor_gyro","angularVelocity")):
                vector=message[field]
                lookup[name][float_key(vector.get("x",0),-vector.get("y",0),-vector.get("z",0))].append(stamp)
    expected={t for t in source if start<=t<=end}
    source_window=[t for t in source if start<=t<=end]
    result=dict(window_start_us=start,window_end_us=end,source_rows=len(source_window),
        source_intervals_all_4000_us=all(b-a==4000 for a,b in zip(source_window,source_window[1:])),raw={},integrated={})
    for name in lookup:
        data=log.get_dataset(name).data
        rows=[]
        matched=[]
        unmatched=ambiguous=0
        for i,t in enumerate(data["timestamp_sample"]):
            t=int(t)
            if not start<=t<=end: continue
            matches=lookup[name].get(float_key(data["x"][i],data["y"][i],data["z"][i]),[])
            unmatched+=len(matches)==0
            ambiguous+=len(matches)>1
            if len(matches)!=1: continue
            measured=matches[0]
            matched.append(measured)
            rows.append(dict(sample_us=t,publish_us=int(data["timestamp"][i]),measured_us=measured,offset_us=t-measured))
        with (output/f"{name}-matched.csv").open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=("sample_us","publish_us","measured_us","offset_us"))
            writer.writeheader()
            writer.writerows(rows)
        result["raw"][name]=dict(unique_matches=len(rows),unmatched=unmatched,ambiguous=ambiguous,
            missing_source_rows=len(expected-set(matched)),unexpected_source_rows=len(set(matched)-expected),
            nonzero_timestamp_offsets=sum(r["offset_us"]!=0 for r in rows),
            sample_publication_timestamps_agree=all(r["sample_us"]==r["publish_us"] for r in rows))
    stamps={}
    upper=2*int(log.initial_parameters["EKF2_PREDICT_US"])
    for name,time_field,accel_field,gyro_field in (("vehicle_imu","timestamp_sample","delta_velocity_dt","delta_angle_dt"),
            ("sensor_combined","timestamp","accelerometer_integral_dt","gyro_integral_dt")):
        data=log.get_dataset(name).data
        rows=[dict(timestamp_us=int(t),accel_dt_us=int(data[accel_field][i]),gyro_dt_us=int(data[gyro_field][i]))
            for i,t in enumerate(data[time_field]) if start<=int(t)<=end]
        stamps[name]={r["timestamp_us"] for r in rows}
        with (output/f"{name}.csv").open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=("timestamp_us","accel_dt_us","gyro_dt_us"))
            writer.writeheader()
            writer.writerows(rows)
        result["integrated"][name]=dict(rows=len(rows),maximum_accel_dt_us=max((r["accel_dt_us"] for r in rows),default=None),
            maximum_gyro_dt_us=max((r["gyro_dt_us"] for r in rows),default=None),
            oversized_intervals=sum(max(r["accel_dt_us"],r["gyro_dt_us"])>upper for r in rows),
            nonpositive_intervals=sum(min(r["accel_dt_us"],r["gyro_dt_us"])<=0 for r in rows))
    result["integrator_packets_absent_from_estimator_input"]=sorted(stamps["vehicle_imu"]-stamps["sensor_combined"])
    result["estimator_input_without_integrator_packet"]=sorted(stamps["sensor_combined"]-stamps["vehicle_imu"])
    result["original_raw_and_integrated_checks_passed"]=bool(expected and result["source_intervals_all_4000_us"] and
        all(not any(r[k] for k in ("unmatched","ambiguous","missing_source_rows","unexpected_source_rows","nonzero_timestamp_offsets"))
            and r["unique_matches"]==len(expected) and r["sample_publication_timestamps_agree"] for r in result["raw"].values()) and
        all(r["rows"] and not r["oversized_intervals"] and not r["nonpositive_intervals"] for r in result["integrated"].values()) and
        not result["integrator_packets_absent_from_estimator_input"] and not result["estimator_input_without_integrator_packet"])
    (output/"imu-audit.json").write_text(json.dumps(result,indent=2)+"\n")
    return result
