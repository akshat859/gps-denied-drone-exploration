"""Relink isolated PX4 timing variants from copied source and installed libraries.

No Ninja build or post-link command is executed against the installed tree.
Only the compiler/linker commands are reused, with all outputs redirected.
"""
import argparse
import hashlib
import json
import re
import shlex
import shutil
import subprocess
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def complete_frontends(installed_bin, output_bin):
    """Keep every module entry point bound to the variant, including startup aliases."""
    for source in installed_bin.iterdir():
        if source.name=="px4":
            continue
        target=output_bin/source.name
        if source.is_symlink():
            assert source.resolve()==(installed_bin/"px4").resolve()
            if not target.is_symlink():
                assert not target.exists()
                target.symlink_to("px4")
        elif source.is_file():
            assert source.name=="px4-alias.sh"
            if not target.exists():
                shutil.copyfile(source,target)
            assert sha(source)==sha(target)


def replace_once(text, old, new):
    assert text.count(old) == 1, old[:100]
    return text.replace(old, new)


def instrument_imu(text, queue, ordered):
    for kind, name in (("A", "accel"), ("G", "gyro")):
        anchor = f"\t\tif (_sensor_{name}_sub.get_last_generation() != _{name}_last_generation + 1) {{"
        trace = f'''\t\tif ({name}.timestamp_sample >= 35000000 && {name}.timestamp_sample <= 50000000) {{
            PX4_INFO_RAW("IMU_TRACE,{kind},%llu,%u,%u,%llu,%llu\\n",
                (unsigned long long)hrt_absolute_time(), _sensor_{name}_sub.get_last_generation(),
                _{name}_last_generation, (unsigned long long){name}.timestamp_sample,
                (unsigned long long)_{name}_timestamp_sample_last);
        }}
'''
        text = replace_once(text, anchor, trace+anchor)
    anchor = "\t\t\t_vehicle_imu_pub.publish(imu);"
    trace = '''\t\t\tif (imu.timestamp_sample >= 35000000 && imu.timestamp_sample <= 50000000) {
                PX4_INFO_RAW("IMU_TRACE,P,%llu,%llu,%u,%u\\n",
                    (unsigned long long)imu.timestamp, (unsigned long long)imu.timestamp_sample,
                    imu.delta_velocity_dt, imu.delta_angle_dt);
            }
'''
    text = replace_once(text, anchor, trace+anchor)
    if queue != 8:
        text = replace_once(text, "math::max(sensor_accel_s::ORB_QUEUE_LENGTH, sensor_gyro_s::ORB_QUEUE_LENGTH)", str(queue))
        text = replace_once(text, "sensor_accel_sub_updates < sensor_accel_s::ORB_QUEUE_LENGTH", f"sensor_accel_sub_updates < {queue}")
    if ordered:
        start = text.index("\t\t// monitor scheduling latency and force catch up")
        end = text.index("\t\t// update gyro until integrator ready", start)
        text = text[:start]+"\t\t// Experiment: retain packet boundaries while draining retained samples.\n\n"+text[end:]
        text = replace_once(text, "\t\t\tif (Publish()) {\n\t\t\t\tbreak;", "\t\t\tif (Publish()) {\n                if (_sensor_gyro_sub.updated() || _sensor_accel_sub.updated()) { ScheduleNow(); }\n\t\t\t\tbreak;")
    return text


def instrument_ekf(text, ordered):
    anchor = "\t\timu_updated = _sensor_combined_sub.update(&sensor_combined);"
    trace = '''
        if (imu_updated && sensor_combined.timestamp >= 35000000 && sensor_combined.timestamp <= 50000000) {
            PX4_INFO_RAW("IMU_TRACE,E,%llu,%u,%u,%llu,%u,%u\\n",
                (unsigned long long)hrt_absolute_time(), _sensor_combined_sub.get_last_generation(),
                last_generation, (unsigned long long)sensor_combined.timestamp,
                sensor_combined.accelerometer_integral_dt, sensor_combined.gyro_integral_dt);
        }
'''
    text = replace_once(text, anchor, anchor+trace)
    if ordered:
        start = text.index("void EKF2::Run()")
        brace = text.index("{", start)
        depth = 1
        i = brace+1
        while depth:
            depth += (text[i] == "{")-(text[i] == "}")
            i += 1
        text = text[:i-1]+"\n    if (!_multi_mode && _sensor_combined_sub.updated()) { ScheduleNow(); }\n"+text[i-1:]
    return text


def compile_copy(entry, source, target, include, log):
    original = shlex.split(entry["command"])
    command = [original[0], "-I"+str(include)]
    skip = False
    for token in original[1:]:
        if skip:
            skip = False
        elif token == "-o":
            skip = True
        elif token not in ("-c", entry["file"]):
            command.append(token)
    command += ["-c", str(source), "-o", str(target)]
    result = subprocess.run(command, cwd=entry["directory"], capture_output=True, text=True)
    log.write(result.stdout+result.stderr)
    if result.returncode:
        raise RuntimeError(result.stderr[-5000:])
    return command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=Path.home()/"PX4-Autopilot")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--labels",nargs="+",choices=("trace8","queue64","ordered64"),default=("trace8","queue64","ordered64"))
    parser.add_argument("--trace-end-us",type=int,default=50_000_000)
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    build = args.px4/"build/px4_sitl_default"
    installed_binary_hash = sha(build/"bin/px4")
    entries = json.loads((build/"compile_commands.json").read_text())
    commands = subprocess.check_output(["ninja", "-t", "commands", "bin/px4"], cwd=build, text=True)
    final = commands.splitlines()[-1]
    # Ignore shell no-op and all post-link symlink mutations in the Ninja command.
    link = shlex.split(final.split(" && ")[1])
    assert link[0] == "/usr/bin/c++" and link.count("-o") == 1
    input_hashes = {}
    for token in link:
        if token.endswith((".a", ".o", ".so")) or ".so." in token:
            path = Path(token)
            path = path if path.is_absolute() else build/path
            input_hashes[str(path)] = sha(path)
    (args.output/"installed-link-input-hashes.json").write_text(json.dumps(input_hashes, indent=2)+"\n")
    for label, queue, ordered in (("trace8", 8, False), ("queue64", 64, False), ("ordered64", 64, True)):
        if label not in args.labels:
            continue
        root = args.output/label
        root.mkdir()
        source_dir = root/"source"
        source_dir.mkdir()
        replacements = {}
        compile_commands = []
        specs = [("src/modules/sensors/vehicle_imu/VehicleIMU.cpp", "src/modules/sensors/vehicle_imu/libvehicle_imu.a", "imu"),
                 ("src/modules/ekf2/EKF2.cpp", "src/modules/ekf2/libmodules__ekf2.a", "ekf")]
        if ordered:
            specs.append(("src/modules/sensors/sensors.cpp", "src/modules/sensors/libmodules__sensors.a", "sensors"))
        with (root/"build.log").open("w") as log:
            for relative, library, kind in specs:
                original = args.px4/relative
                source = source_dir/original.name
                text = original.read_text()
                if kind == "imu":
                    text = instrument_imu(text, queue, ordered)
                elif kind == "ekf":
                    text = instrument_ekf(text, ordered)
                else:
                    anchor = "\tperf_end(_loop_perf);\n}"
                    text = replace_once(text, anchor, "    for (auto &sub : _vehicle_imu_sub) { if (sub.updated()) { ScheduleNow(); break; } }\n"+anchor)
                text=text.replace("<= 50000000",f"<= {args.trace_end_us}")
                source.write_text(text)
                entry = next(e for e in entries if e["file"] == str(original))
                target = root/(original.name+".o")
                compile_commands.append(compile_copy(entry, source, target, original.parent, log))
                lib = root/Path(library).name
                shutil.copyfile(build/library, lib)
                subprocess.run(["ar", "r", str(lib), str(target)], check=True)
                replacements[library] = str(lib)
                # Preserve directly included local headers for this copied translation unit.
                for name in re.findall(r'^#include "([^"/]+)"', text, re.MULTILINE):
                    if (original.parent/name).is_file():
                        shutil.copyfile(original.parent/name, source_dir/name)
            if queue != 8:
                library = root/"libuorb_msgs.a"
                shutil.copyfile(build/"msg/libuorb_msgs.a", library)
                for topic in ("sensor_accel", "sensor_gyro", "vehicle_imu", "sensor_combined"):
                    original = build/f"msg/topics_sources/{topic}.cpp"
                    source = source_dir/original.name
                    text = original.read_text()
                    text,n = re.subn(r"(ORB_DEFINE\([^\n]+, )\d+(\);)", rf"\g<1>{queue}\2", text)
                    assert n == 1
                    source.write_text(text)
                    entry = next(e for e in entries if e["file"] == str(original))
                    target = root/(original.name+".o")
                    compile_commands.append(compile_copy(entry, source, target, original.parent, log))
                    subprocess.run(["ar", "r", str(library), str(target)], check=True)
                replacements["msg/libuorb_msgs.a"] = str(library)
            output = root/"bin"
            output.mkdir()
            executable = output/"px4"
            variant_link = []
            out_next = False
            for token in link:
                if out_next:
                    variant_link.append(str(executable))
                    out_next = False
                elif token == "-o":
                    variant_link.append(token)
                    out_next = True
                else:
                    variant_link.append(replacements.get(token, token))
            result = subprocess.run(variant_link, cwd=build, capture_output=True, text=True)
            log.write(result.stdout+result.stderr)
            if result.returncode:
                raise RuntimeError(result.stderr[-6000:])
        complete_frontends(build/"bin",output)
        metadata = dict(label=label, queue_runtime_metadata=queue, ordered_rescheduling=ordered,
            simulation_diagnostic_only=True, installed_px4_modified=False,
            installed_binary_sha256=installed_binary_hash, executable_sha256=sha(executable),
            compile_commands=compile_commands, link_command=variant_link,
            replaced_libraries=replacements,
            source_hashes={p.name:sha(p) for p in source_dir.iterdir()},
            queue_details="Runtime metadata for raw accel/gyro and integrated vehicle_imu/sensor_combined. Message layout and generated header constants unchanged; VehicleIMU read-loop bounds explicitly match runtime capacity.")
        (root/"build-metadata.json").write_text(json.dumps(metadata, indent=2)+"\n")
        print(json.dumps(dict(built=label, binary=str(executable), sha256=sha(executable))), flush=True)
    assert sha(build/"bin/px4") == installed_binary_hash
    assert all(sha(Path(p)) == h for p,h in input_hashes.items())


if __name__ == "__main__":
    main()
