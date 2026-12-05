#!/usr/bin/env python3
"""Ask the existing Codex login for a bounded JSON proposal; no robot execution.

Model access is opt-in (--request-model). The isolated invocation disables
tool providers and uses a read-only sandbox. Event inspection is an additional
fail-closed check, not the mechanism that prevents physical control.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import time

from digital_twin_state import DEFAULT_MAPPING, DEFAULT_TELEMETRY, read_snapshot
from twin_motion_plan import PLAN_SCHEMA, finite, load_plan, plan_summary, validate_plan

MODEL = 'gpt-6-astra'
MAX_OUTPUT_BYTES = 2*1024*1024
DISABLED_FEATURES = ('shell_tool', 'shell_snapshot', 'shell_snapshot_v2', 'plugins', 'remote_plugin',
    'recommended_plugins', 'apps', 'enable_mcp_apps', 'multi_agent', 'multi_agent_v2',
    'multi_agent_v2_dynamic_tools', 'hooks', 'browser_use', 'browser_use_external',
    'browser_use_full_cdp_access', 'in_app_browser', 'computer_use', 'code_mode',
    'code_mode_host', 'code_mode_only', 'code_mode_prewarm', 'code_mode_tool_search',
    'view_image', 'image_generation', 'goals', 'memories', 'external_agent_memory_import',
    'skill_search', 'skill_mcp_dependency_install', 'standalone_web_search')
ALLOWED_EVENTS = {'thread.started', 'turn.started', 'turn.completed', 'item.started', 'item.updated', 'item.completed'}
ALLOWED_ITEMS = {'reasoning', 'agent_message'}
CODE_MODE_DISABLED_STARTUP_MESSAGE = (
    'Code Mode is unavailable because code-mode host is disabled. Code mode will fail closed; '
    'enable `features.code_mode_host` and install `codex-code-mode-host`.')


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def compact_state(snapshot):
    """Explicit allowlist: no image bytes, device paths, source files or secrets."""
    if not isinstance(snapshot, dict) or snapshot.get('kind') != 'digital_twin_snapshot':
        raise ValueError('Expected digital_twin_snapshot')
    positions = snapshot.get('joint_positions_rad_m', {})
    joint_pattern = r'(openarm_(left|right)_joint[1-7]|(front|rear)_(left|right)_(steer|wheel)_joint|lift_joint|(lh|rh)_(thumb_cmc_(pitch|yaw)|(index|middle|ring|pinky)_mcp_pitch))'
    if (not isinstance(positions, dict) or len(positions) > 45 or any(not finite(v) for v in positions.values())
            or any(not isinstance(n, str) or re.fullmatch(joint_pattern, n) is None for n in positions)):
        raise ValueError('Invalid named joint data')
    base = snapshot.get('base_pose') or {}
    state = dict(boot_id=snapshot.get('boot_id'), captured_monotonic_ns=snapshot.get('captured_monotonic_ns'),
                 mapping_sha256=snapshot.get('mapping_sha256'), joint_positions_rad_m=dict(positions),
                 joint_calibration={n: snapshot.get('joint_quality', {}).get(n, {}).get('calibrated') is True
                                    for n in positions},
                 base_pose_available=base.get('valid') is True,
                 base_source_identity=base.get('identity'),
                 modality_available={name: value.get('valid') is True
                    for name, value in snapshot.get('modalities', {}).items() if isinstance(value, dict)},
                 real_execution_available=False)
    if not isinstance(state['boot_id'], str) or not state['boot_id'] or not finite(state['captured_monotonic_ns']):
        raise ValueError('Missing snapshot identity')
    # Output is deliberately small enough to inspect before the network request.
    if len(json.dumps(state, allow_nan=False)) > 16000:
        raise ValueError('State exceeds the selected-data size limit')
    return state


def make_prompt(intent, state):
    if not isinstance(intent, str) or not 1 <= len(intent.strip()) <= 1200:
        raise ValueError('Intent must contain 1–1200 characters')
    return ('Return only the requested JSON schema. You are proposing a MuJoCo KINEMATIC PREVIEW, '
            'not executing a robot. Do not call any tool or run code. Model: '+MODEL+'.\n'
            'Rules: 1–4 steps; each duration_s in [3,12]; hypot(dx_m,dy_m)<=0.30; '
            'abs(yaw_deg)<=15; sum of translation norms<=1.0 metre. x forward, y left, '
            'yaw positive counterclockwise. Each base displacement uses the step initial body frame. '
            'arm_cue and hand_cue in none/left/right/both. elbow_delta_deg in [0,25], '
            'finger_raw_delta in [-32,0]; use zero amplitude if cue=none. Arms/fingers return '
            'to their initial positions at each step end; base displacement remains. '
            'The purpose is a distinct, simple social/navigation expression. No arbitrary joints, '
            'commands, code, actuators, services or extra fields. intent_zh is concise Chinese. '
            'All mappings/contacts are provisional; never claim hardware safety or physical completion.\n'
            'Requested expression:\n'+intent.strip()+'\nSelected current state:\n'
            +json.dumps(state, ensure_ascii=False, allow_nan=False))


def resolve_executable(explicit=None):
    """Find the CLI under an interactive or minimal systemd PATH.

    The standalone installer keeps its user entrypoint in ~/.local/bin, which
    system services need not include in PATH. Only executable files are used;
    login/config directories and the process environment remain untouched.
    """
    def checked(value):
        if not value:
            return None
        path = Path(value)
        try:
            return str(path.resolve()) if path.is_file() and os.access(path, os.X_OK) else None
        except (OSError, RuntimeError):
            return None

    if explicit:
        value = os.fspath(explicit)
        return checked(value if os.sep in value else shutil.which(value))
    found = checked(shutil.which('codex'))
    return found or checked(Path.home()/'.local/bin/codex')


def build_command(executable, folder):
    folder = Path(folder)
    command = [str(executable), '--no-daemon', 'exec', '--ignore-user-config', '--ignore-rules',
               '--ephemeral', '--skip-git-repo-check', '--sandbox', 'read-only',
               '--model', MODEL, '--color', 'never', '--json', '--cd', str(folder),
               '--output-schema', str(folder/'schema.json'),
               '--output-last-message', str(folder/'proposal.json'),
               '-c', 'approval_policy="never"', '-c', 'web_search="disabled"',
               '-c', 'model_reasoning_effort="low"', '-c', 'project_doc_max_bytes=0',
               '-c', 'suppress_unstable_features_warning=true',
               '-c', 'mcp_servers={}', '-c', 'features.skip_host_skill_discovery=true']
    for name in DISABLED_FEATURES:
        command += ['-c', 'features.'+name+'=false']
    return command+['-']


def selected_environment():
    allowed = ('HOME', 'PATH', 'LANG', 'LC_ALL', 'LC_CTYPE', 'USER', 'LOGNAME',
               'XDG_CONFIG_HOME', 'XDG_DATA_HOME', 'XDG_CACHE_HOME', 'XDG_RUNTIME_DIR',
               'SSL_CERT_FILE', 'SSL_CERT_DIR', 'HTTP_PROXY', 'HTTPS_PROXY', 'ALL_PROXY', 'NO_PROXY')
    # Preserve the existing HOME for Codex's own login handling; never read auth
    # files or create/replace CODEX_HOME. API keys and ROS variables are omitted.
    return {key: os.environ[key] for key in allowed if key in os.environ}


def redact(text):
    text = re.sub(r'(?i)(Bearer\s+)[^\s"\']+', r'\1[REDACTED]', text)
    text = re.sub(r'\bsk-[A-Za-z0-9_-]{8,}', '[REDACTED]', text)
    return re.sub(r'(?i)(["\']?(?:access_token|refresh_token|api_key)["\']?\s*[:=]\s*["\'])[^"\']+',
                  r'\1[REDACTED]', text)


def inspect_events(text):
    events = []
    thread_started, turn_started, accepted_diagnostics = False, False, 0
    for line in text.splitlines():
        if not line.strip():
            continue
        event = json.loads(line)
        if not isinstance(event, dict) or event.get('type') not in ALLOWED_EVENTS:
            raise ValueError('Unexpected or failed Codex event; proposal rejected')
        if event['type'] == 'thread.started':
            thread_started = True
        if event['type'] == 'turn.started':
            turn_started = True
        if event['type'].startswith('item.'):
            item = event.get('item')
            if isinstance(item, dict) and item.get('type') == 'error':
                # CLI 0.162.1 reports an intentionally disabled Code Mode host
                # as an error-shaped startup notice. Accept this one exact
                # notice once, after thread creation and before any model turn.
                # Runtime errors, other diagnostics and every tool stay blocked.
                accepted = (thread_started and not turn_started and accepted_diagnostics == 0
                            and event['type'] == 'item.completed'
                            and set(item) <= {'id', 'type', 'message'}
                            and item.get('message') == CODE_MODE_DISABLED_STARTUP_MESSAGE)
                if not accepted:
                    raise ValueError('Codex reported an error diagnostic; proposal rejected')
                accepted_diagnostics += 1
            elif not isinstance(item, dict) or item.get('type') not in ALLOWED_ITEMS:
                raise ValueError('Tool or unknown item observed; proposal rejected')
        events.append(event)
    if not any(e['type'] == 'turn.completed' for e in events):
        raise ValueError('Codex turn did not complete')
    return events


def rejection_diagnostics(text):
    """Keep bounded CLI error messages, never tool arguments or tool output.

    Some CLI startup diagnostics use item.type=error even when the subsequent
    turn finishes. Their severity cannot be inferred from a zero exit status,
    so this function records evidence without changing the rejection policy.
    """
    result, turn_started = [], False
    for line in text.splitlines():
        try:
            row = json.loads(line)
            if not isinstance(row, dict):
                raise ValueError('Not an event object')
            item = row.get('item') if isinstance(row.get('item'), dict) else {}
            summary = dict(type=row.get('type'), item_type=item.get('type'), before_turn=not turn_started)
            if row.get('type') == 'turn.started':
                turn_started = True
            if item.get('type') == 'error':
                message = item.get('message')
                if isinstance(message, str):
                    summary['diagnostic_message'] = redact(message)[:2000]
                else:
                    summary['diagnostic_message'] = 'No string message field in CLI error item'
            result.append(summary)
        except (ValueError, AttributeError):
            result.append(dict(type='malformed_event'))
    return result


def _stop_process_group(process):
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.communicate(timeout=2.)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.communicate(timeout=2.)


def request_proposal(intent, snapshot, audit_dir, *, timeout_s=120., popen_factory=None, executable=None):
    """Only explicit callers request model access; default tests inject Popen."""
    if not finite(timeout_s) or not 1 <= timeout_s <= 300:
        raise ValueError('Model timeout must be 1–300 seconds')
    state = compact_state(snapshot)
    prompt = make_prompt(intent, state)
    # An injected subprocess can use a non-existent marker executable without
    # resolving or launching a real binary. Production always validates it.
    executable = executable if popen_factory is not None and executable else resolve_executable(executable)
    if not executable:
        raise RuntimeError('Codex CLI executable not found in service PATH or ~/.local/bin')
    audit_dir = Path(audit_dir)
    audit_dir.mkdir(parents=True, exist_ok=True)
    (audit_dir/'selected_state.json').write_text(json.dumps(state, ensure_ascii=False, indent=2)+'\n')
    factory = popen_factory or subprocess.Popen
    started = time.monotonic()
    metadata = dict(model=MODEL, auth='existing_Codex_login', isolated_working_directory=True,
                    tools_disabled=list(DISABLED_FEATURES), shell=False, sandbox='read-only',
                    request_state_sha256=digest(state), hardware_execution_available=False,
                    accepted_startup_diagnostics=[])
    try:
        with tempfile.TemporaryDirectory(prefix='svtrobo-plan-') as tmp:
            folder = Path(tmp)
            (folder/'schema.json').write_text(json.dumps(PLAN_SCHEMA))
            with (folder/'events.jsonl').open('w+b') as out, (folder/'stderr.log').open('w+b') as err:
                process = factory(build_command(executable, folder), cwd=folder,
                    stdin=subprocess.PIPE, stdout=out, stderr=err, shell=False,
                    start_new_session=True, env=selected_environment())
                try:
                    process.communicate(input=prompt.encode(), timeout=timeout_s)
                except BaseException:
                    _stop_process_group(process)
                    raise
                metadata['returncode'] = process.returncode
                if out.tell() > MAX_OUTPUT_BYTES or err.tell() > MAX_OUTPUT_BYTES:
                    raise ValueError('Codex output exceeded bounded audit size')
                out.seek(0); event_text = out.read(MAX_OUTPUT_BYTES+1).decode(errors='replace')
                err.seek(0); error_text = err.read(MAX_OUTPUT_BYTES+1).decode(errors='replace')
            # Save sanitized diagnostics, but never tool arguments/results from
            # an unexpected tool event: only its event/item type is recorded.
            (audit_dir/'stderr.log').write_text(redact(error_text))
            if process.returncode != 0:
                raise RuntimeError('Codex exited unsuccessfully; see sanitized stderr.log')
            try:
                events = inspect_events(event_text)
            except (ValueError, TypeError) as exc:
                types = rejection_diagnostics(event_text)
                (audit_dir/'rejected_event_types.json').write_text(json.dumps(types, indent=2)+'\n')
                raise ValueError(str(exc)) from exc
            (audit_dir/'events.jsonl').write_text(redact('\n'.join(json.dumps(e, ensure_ascii=False) for e in events))+'\n')
            metadata['accepted_startup_diagnostics'] = [
                dict(reason='code_mode_host_intentionally_disabled', message=e['item']['message'])
                for e in events if isinstance(e.get('item'), dict) and e['item'].get('type') == 'error']
            plan = load_plan(folder/'proposal.json')
            metadata.update(completed=True, elapsed_s=time.monotonic()-started)
            return plan, metadata, state
    except BaseException:
        metadata.update(completed=False, elapsed_s=time.monotonic()-started)
        raise
    finally:
        (audit_dir/'invocation.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n')


def make_report(plan, snapshot, generation=None):
    plan = validate_plan(plan)
    state = compact_state(snapshot)
    return dict(schema_version=1, kind='twin_motion_plan_report', plan=plan,
                plan_sha256=digest(plan), original_context=state, original_context_sha256=digest(state),
                generation=generation, validation=plan_summary(plan),
                hardware_execution_eligible=False, physical_execution_performed=False,
                note='Viewer may reinterpret this proposal against a new frozen live reference; '
                     'that is a local preview, never an approved physical trajectory.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--validate', type=Path, help='Validate local JSON without any model call')
    source.add_argument('--request-model', action='store_true', help='Use the existing Codex login explicitly')
    parser.add_argument('--intent', default='做一个简短的双臂邀请跟随动作，同时缓慢前进。')
    parser.add_argument('--mapping', type=Path, default=DEFAULT_MAPPING)
    parser.add_argument('--telemetry-dir', type=Path, default=DEFAULT_TELEMETRY)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--audit-dir', type=Path)
    parser.add_argument('--timeout-s', type=float, default=120.)
    args = parser.parse_args(argv)
    snapshot = read_snapshot(args.telemetry_dir, args.mapping)
    if args.request_model:
        audit = args.audit_dir or args.output.parent/(args.output.stem+'_audit')
        plan, generation, unused = request_proposal(args.intent, snapshot, audit, timeout_s=args.timeout_s)
    else:
        plan, generation = load_plan(args.validate), {'mode': 'local_json_only', 'model_called': False}
    report = make_report(plan, snapshot, generation)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(json.dumps(dict(output=str(args.output), plan_sha256=report['plan_sha256'],
                         hardware_execution_eligible=False), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
