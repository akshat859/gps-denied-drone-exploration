"""Preserve native pose diagnoses and an explicitly authorized handoff update."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.pose_receiver_instrumentation import remove_pose_trace


def read(p): return json.loads(p.read_text())


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''): h.update(block)
    return h.hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--px4',type=Path,default=Path.home()/'PX4-Autopilot')
    args=parser.parse_args(); args.output.mkdir(parents=True,exist_ok=False)
    base=Path('output/gazebo')
    prior=base/'measured-lidar-clock-evidence-2026-12-03-v2'
    previous=read(prior/'completion-validation.json')
    assert previous['source_archive_sha256']=='cbd09611488cd2b7c8acc70b1fc016eaeef768723b022fc408ee7483b8b41259'
    with zipfile.ZipFile(prior/'diagnostic-source.zip') as archive:
        assert archive.read('evidence/artifact-manifest.json')==(prior/'artifact-manifest.json').read_bytes()
    expected={p:v['sha256'] for p,v in read(prior/'artifact-manifest.json').items()}
    expected[str(prior/'diagnostic-source.zip')]=previous['source_archive_sha256']
    expected[str(prior/'completion-validation.json')]=sha(prior/'completion-validation.json')
    production=read(base/'lidar-east-wall-combined-verification-2026-11-28/source-hashes.json')
    assert len(production)==32
    expected.update(production)
    backup=Path('output/handoff/2026-12-03/handoff-before-update.md')
    expected[str(backup)]='b89acb6afd0c14a567a03c3880b76a5593bc31eeff947d8541ae509b52e13a4b'
    assert all(sha(Path(p))==h for p,h in expected.items())
    migration=read(Path('output/handoff/2026-12-03/handoff-update.json'))
    assert migration['user_requested_update'] and migration['previous_sha256']==expected[str(backup)]
    assert migration['current_sha256']==sha(Path('docs/handoff-prompt.md'))
    old=read(base/'native-clock-confirmation-build-2026-12-03/build-metadata.json')
    build=base/'pose-receiver-trace-build-2026-12-03-v2'
    metadata=read(build/'build-metadata.json')
    assert metadata['build_returncode']==metadata['configure_returncode']==0
    assert metadata['pose_receiver_trace']
    assert all(metadata['changed_source_sha256'][p]==h for p,h in old['changed_source_sha256'].items())
    assert set(metadata['changed_source_sha256'])-set(old['changed_source_sha256'])=={'src/modules/mavlink/mavlink_receiver.cpp'}
    assert all(sha(build/'source'/p)==h for p,h in metadata['changed_source_sha256'].items())
    assert remove_pose_trace((build/'source/src/modules/mavlink/mavlink_receiver.cpp').read_text())==(args.px4/'src/modules/mavlink/mavlink_receiver.cpp').read_text()
    assert sha(build/'bin/px4')==metadata['candidate_binary_sha256']
    assert metadata['candidate_binary_sha256']=='54971dee0095c23b90aed2248ad8f16b7a8be8f1c182a64c0ff7fb064c2c3696'
    assert sha(args.px4/'build/px4_sitl_default/bin/px4')==old['installed_binary_sha256']==metadata['installed_binary_sha256']
    assert subprocess.run(['pgrep','-x','px4'],stdout=subprocess.DEVNULL).returncode==1
    processes=subprocess.check_output(['ps','-eo','pid,comm,args'],text=True)
    assert not any('gz sim -s -r --headless-rendering' in r or 'gz topic -e -t' in r for r in processes.splitlines())
    folders=[build,base/'pose-receiver-trace-build-2026-12-03',base/'pose-receiver-trace-preflight-2026-12-03',Path('output/handoff/2026-12-03'),
        base/'pose-receiver-clean-2026-12-03',base/'pose-receiver-clean-strict-2026-12-03',base/'pose-receiver-clean-diagnosis-2026-12-03']
    failed_clean=read(base/'pose-receiver-clean-strict-2026-12-03/qualification.json')
    assert not failed_clean['unarmed_measured_lidar_qualified']
    assert failed_clean['first_stop']['reason']=='native_clock_silence'
    strict_results={}; diagnoses={}; frozen=None; config=None; protocol=None
    for label in ('clean','native-restart'):
        suffix='-v2' if label=='clean' else ''
        run=base/(f'pose-receiver-{label}-2026-12-03'+suffix)
        strict=base/(f'pose-receiver-{label}-strict-2026-12-03'+suffix)
        diagnosis=base/(f'pose-receiver-{label}-diagnosis-2026-12-03'+suffix)
        folders.extend((run,strict,diagnosis))
        result=read(strict/'qualification.json'); diagnostic=read(diagnosis/'diagnosis.json')
        strict_results[label]=result; diagnoses[label]=diagnostic
        assert diagnostic['original_strict_qualified']==result['unarmed_measured_lidar_qualified']
        assert diagnostic['original_failed_checks']==result['failed_checks']
        assert not result['airborne_qualified'] and not result['coverage_flight']
        assert all(sha(Path(p))==h for p,h in result['source_hashes'].items())
        assert all(sha(Path(p))==h for p,h in diagnostic['inputs'].items())
        hashes=read(run/'source-hashes.json')
        assert all(sha(Path(p))==h==sha(run/'source-at-capture'/p) for p,h in hashes.items())
        capture=read(run/'capture-events.json')
        assert capture['completed'] and capture['controller_error'] is None and not capture.get('observer_finish_error')
        assert capture['source_hashes_unchanged'] and capture['exit_codes']==[0]*6
        assert not capture['controller_armed_at_return'] and capture['cleanup_disarm_confirmed']
        assert capture['px4_binary_sha256']==metadata['candidate_binary_sha256']
        current_config={k:capture[k] for k in ('px4_binary_sha256','world_sha256','model_files_sha256','parameter_overrides','additional_logger_topics')}
        current_protocol=read(run/'declared-protocol.json')
        if frozen is None: frozen,config,protocol=hashes,current_config,current_protocol
        else: assert (frozen,config,protocol)==(hashes,current_config,current_protocol)
        if label=='clean':
            assert result['unarmed_measured_lidar_qualified']
            assert diagnostic['every_wire_pose_has_valid_native_publication']
        else:
            assert all(result['checks'][k] for k in ('actual_owned_native_process_restarted',
                'replacement_native_alive_without_reopening','native_loss_observed_before_replacement',
                'fault_does_not_reopen','no_mission_or_pose_writes_after_inhibition'))
    tests=base/'pose-receiver-trace-preflight-2026-12-03/tests.log'
    first_run=base/'pose-receiver-clean-2026-12-03'
    assert read(first_run/'source-hashes.json')==frozen
    assert all(sha(Path(p))==h for p,h in failed_clean['source_hashes'].items())
    first_diagnosis=read(base/'pose-receiver-clean-diagnosis-2026-12-03/diagnosis.json')
    assert first_diagnosis['every_wire_pose_has_valid_native_publication']
    assert first_diagnosis['classifications']['all_stages_recorded']==475
    assert 'Ran 110 tests' in tests.read_text() and '\nOK\n' in tests.read_text()
    manifest={str(p):dict(bytes=p.stat().st_size,sha256=sha(p))
        for folder in folders for p in folder.rglob('*') if p.is_file() and not p.is_symlink()}
    (args.output/'artifact-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    sources=[Path(p) for p in ('gazebo/pose_receiver_instrumentation.py','gazebo/analyze_pose_receiver_trace.py',
        'gazebo/build_isolated_imu_px4.py','gazebo/check_pose_receiver_trace.py','tests/test_pose_receiver_trace.py',
        'README.md','docs/project-direction.md','docs/handoff-prompt.md','docs/pose-receiver-trace-2026-12-03.md')]
    archive=args.output/'diagnostic-source.zip'
    with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
        for p in sources: z.write(p,'current-project/'+p.as_posix())
        for folder in folders:
            for p in folder.rglob('*'):
                if p.is_file() and not p.is_symlink() and p.suffix in ('.json','.py','.patch','.md','.csv'):
                    z.write(p,'diagnostics/'+p.as_posix())
        for p in (build/'source').rglob('*'):
            if p.is_file(): z.write(p,'native-source/'+p.relative_to(build/'source').as_posix())
        for p in (args.output/'artifact-manifest.json',tests): z.write(p,'evidence/'+p.name)
    with zipfile.ZipFile(archive) as z: assert z.testzip() is None
    final=dict(integrity_checks_passed=True,focused_tests_passed=110,
        original_strict_qualified={k:r['unarmed_measured_lidar_qualified'] for k,r in strict_results.items()},
        original_failed_checks={k:r['failed_checks'] for k,r in strict_results.items()},
        first_clean_freshness_failure_preserved=True,
        native_stage_counts={k:r['classifications'] for k,r in diagnoses.items()},
        production_files_unchanged=32,installed_px4_unchanged=True,previous_handoff_preserved=True,
        handoff_updated_at_user_request=True,current_handoff_sha256=migration['current_sha256'],
        previous_artifacts_rechecked=len(expected),new_artifacts=len(manifest),
        no_remaining_simulator_processes=True,airborne_qualified=False,stopping_fix_qualified=False,
        candidate_promoted=False,coverage_denominator=1788,best_original_passing_confirmed=1785,
        source_archive_sha256=sha(archive),source_archive_crc_passed=True)
    (args.output/'completion-validation.json').write_text(json.dumps(final,indent=2)+'\n')
    print(json.dumps(final,indent=2))


if __name__=='__main__': main()
