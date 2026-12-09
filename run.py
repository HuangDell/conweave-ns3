#!/usr/bin/python3
from genericpath import exists
import hashlib
import json
import math
import subprocess
import os
import time
from xmlrpc.client import boolean
import numpy as np
import copy
import random
from datetime import datetime
import sys
import os
import argparse
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.v5.common.job_membership import read_inputs
from datetime import date

# randomID
random.seed(datetime.now().timestamp())
MAX_RAND_RANGE = 1000000000

# config template
config_template = """TOPOLOGY_FILE config/{topo}.txt
FLOW_FILE {flow_file}

FLOW_INPUT_FILE mix/output/{id}/{id}_in.txt
CNP_OUTPUT_FILE mix/output/{id}/{id}_out_cnp.txt
FCT_OUTPUT_FILE mix/output/{id}/{id}_out_fct.txt
PFC_OUTPUT_FILE mix/output/{id}/{id}_out_pfc.txt
QLEN_MON_FILE mix/output/{id}/{id}_out_qlen.txt
VOQ_MON_FILE mix/output/{id}/{id}_out_voq.txt
VOQ_MON_DETAIL_FILE mix/output/{id}/{id}_out_voq_per_dst.txt
UPLINK_MON_FILE mix/output/{id}/{id}_out_uplink.txt
CONN_MON_FILE mix/output/{id}/{id}_out_conn.txt
PATH_DELAY_MON_FILE mix/output/{id}/{id}_out_path_delay.txt
EST_ERROR_MON_FILE mix/output/{id}/{id}_out_est_error.txt

QLEN_MON_START {qlen_mon_start}
QLEN_MON_END {qlen_mon_end}
SW_MONITORING_INTERVAL {sw_monitoring_interval}

FLOWGEN_START_TIME {flowgen_start_time}
FLOWGEN_STOP_TIME {flowgen_stop_time}
BUFFER_SIZE {buffer_size}

CC_MODE {cc_mode}
LB_MODE {lb_mode}
ENABLE_PFC {enabled_pfc}
ENABLE_IRN {enabled_irn}

CONWEAVE_TX_EXPIRY_TIME {cwh_tx_expiry_time}
CONWEAVE_REPLY_TIMEOUT_EXTRA {cwh_extra_reply_deadline}
CONWEAVE_PATH_PAUSE_TIME {cwh_path_pause_time}
CONWEAVE_EXTRA_VOQ_FLUSH_TIME {cwh_extra_voq_flush_time}
CONWEAVE_DEFAULT_VOQ_WAITING_TIME {cwh_default_voq_waiting_time}

LETFLOW_FLOWLET_TIMEOUT_US {letflow_flowlet_timeout_us}

SFLOWLET_WEIGHT_MODE {sflowlet_weight_mode}
SFLOWLET_EST_TIME_US {sflowlet_est_time_us}
SFLOWLET_EWMA_BETA {sflowlet_ewma_beta}
SFLOWLET_PERSIST_WINDOWS {sflowlet_persist_windows}
SFLOWLET_DEGRADE_RATIO {sflowlet_degrade_ratio}
SFLOWLET_BACKLOG_THRESH_BYTES {sflowlet_backlog_thresh_bytes}
SFLOWLET_FLOWLET_TIMEOUT_US {sflowlet_flowlet_timeout_us}
SFLOWLET_SWITCH_LOG {sflowlet_switch_log}
SFLOWLET_OOO_LOG {sflowlet_ooo_log}
V5_NSUB {v5_nsub}
V5_CHUNK_BYTES {v5_chunk_bytes}
V5_SIZE_GATE_BYTES {v5_size_gate_bytes}
V5_ORACLE_POLICY {v5_oracle_policy}
V5_POLICY {v5_policy}
V5_ORACLE_BAD_SPINE {v5_oracle_bad_spine}
V5_CHUNK_COMMIT_RATE_GBPS {v5_chunk_commit_rate_gbps}
V5_CHUNK_LOG {v5_chunk_log}
V5_QP_POOL {v5_qp_pool}
V5_QP_POOL_SIZE {v5_qp_pool_size}
V5_WQE_LOG {v5_wqe_log}
V5_QP_STATE_LOG {v5_qp_state_log}
V5_ESTIMATOR_ENABLE {v5_estimator_enable}
V5_ESTIMATOR_LOG {v5_estimator_log}
V5_ESTIMATOR_STALE_PERIODS {v5_estimator_stale_periods}
V5_PROBE_PERIOD_US {v5_probe_period_us}
V5_PROBE_BYTES {v5_probe_bytes}
V5_BINARY_HOLD_US {v5_binary_hold_us}
V5_SEQBALANCE_PHI_US {v5_seqbalance_phi_us}
HOST_SENSING_ENABLE {host_sensing_enable}
HOST_SENSING_APP_LANES {host_sensing_app_lanes}
HOST_SENSING_TARGET {host_sensing_target_app_id} {host_sensing_target_source} {host_sensing_target_destination} {host_sensing_target_pg} {host_sensing_target_lane}
HOST_SENSING_TRUTH_LINK {host_sensing_truth_node_a} {host_sensing_truth_node_b}
HOST_SENSING_NOMINAL_RATE_BPS {host_sensing_nominal_rate_bps}
HOST_SENSING_DELIVERY_WINDOW_US {host_sensing_delivery_window_us}
HOST_SENSING_EWMA_BETA {host_sensing_ewma_beta}
HOST_SENSING_PROBE_BYTES {host_sensing_probe_bytes}
HOST_SENSING_PROBE_PERIOD_US {host_sensing_probe_period_us}
HOST_SENSING_PROBE_TIMEOUT_US {host_sensing_probe_timeout_us}
HOST_SENSING_WARMUP_US {host_sensing_warmup_us}
HOST_SENSING_MIN_BASELINE_SAMPLES {host_sensing_min_baseline_samples}
NATIVE_RESOURCE_LOG {native_resource_log}
NATIVE_QP_MECHANISM_LOG {native_qp_mechanism_log}
NATIVE_GROUP_SERVICE_LOG {native_group_service_log}
CONWEAVE_CAUSAL_TRACE {conweave_causal_trace}
CONWEAVE_CAUSAL_TRACE_OUTPUT_FILE mix/output/{id}/{id}_out_conweave_causal_trace.csv
MONITOR_UNTIL_COMPLETE {monitor_until_complete}
NATIVE_RESOURCE_OUTPUT_FILE mix/output/{id}/{id}_out_native_resources.csv
NATIVE_QP_OUTPUT_FILE mix/output/{id}/{id}_out_native_qp.csv
NATIVE_PFC_OUTPUT_FILE mix/output/{id}/{id}_out_native_pfc.csv
NATIVE_PATH_MAP_OUTPUT_FILE mix/output/{id}/{id}_out_native_path_map.csv
NATIVE_DIAG_LOG {native_diag_log}
NATIVE_DIAG_INTERVAL_NS {native_diag_interval_ns}
NATIVE_PATH_COUNTER_OUTPUT_FILE mix/output/{id}/{id}_out_native_path_counter.csv
NATIVE_EVENT_OUTPUT_FILE mix/output/{id}/{id}_out_native_events.csv
FLOWLET_SWITCH_OUTPUT_FILE mix/output/{id}/{id}_out_flowlet_switch.txt
OOO_EVENT_OUTPUT_FILE mix/output/{id}/{id}_out_ooo_events.txt
V5_CHUNK_OUTPUT_FILE mix/output/{id}/{id}_out_v5_chunk.txt
V5_WQE_OUTPUT_FILE mix/output/{id}/{id}_out_v5_wqe.csv
V5_QP_STATE_OUTPUT_FILE mix/output/{id}/{id}_out_v5_qp_state.csv
V5_ESTIMATOR_OUTPUT_FILE mix/output/{id}/{id}_out_v5_estimator.csv
HOST_SENSING_OUTPUT_FILE mix/output/{id}/{id}_out_host_sensing.csv
HOST_PROBE_OUTPUT_FILE mix/output/{id}/{id}_out_host_probe.csv
HOST_PATH_TRUTH_OUTPUT_FILE mix/output/{id}/{id}_out_host_path_truth.csv
HOST_PROBE_TRUTH_OUTPUT_FILE mix/output/{id}/{id}_out_host_probe_truth.csv

ALPHA_RESUME_INTERVAL 1
RATE_DECREASE_INTERVAL 4
CLAMP_TARGET_RATE 0
RP_TIMER 300 
FAST_RECOVERY_TIMES 1
EWMA_GAIN {ewma_gain}
RATE_AI {ai}Mb/s
RATE_HAI {hai}Mb/s
MIN_RATE 100Mb/s
DCTCP_RATE_AI {dctcp_ai}Mb/s

ERROR_RATE_PER_LINK 0.0000
L2_CHUNK_SIZE 4000
L2_ACK_INTERVAL 1
L2_BACK_TO_ZERO 0

RATE_BOUND 1
HAS_WIN {has_win}
VAR_WIN {var_win}
FAST_REACT {fast_react}
MI_THRESH {mi}
INT_MULTI {int_multi}
GLOBAL_T 1
U_TARGET 0.95
MULTI_RATE 0
SAMPLE_FEEDBACK 0

ENABLE_QCN 1
USE_DYNAMIC_PFC_THRESHOLD 1
PACKET_PAYLOAD_SIZE 1000


LINK_DOWN 0 0 0
LINK_DEGRADE_DIRECTION {link_degrade_direction}
LINK_DEGRADE {link_degrade}
KMAX_MAP {kmax_map}
KMIN_MAP {kmin_map}
PMAX_MAP {pmax_map}
LOAD {load}
RANDOM_SEED {random_seed}
"""


# LB/CC mode matching
cc_modes = {
    "dcqcn": 1,
    "hpcc": 3,
    "timely": 7,
    "dctcp": 8,
    "odin": 9,
    "powertcp": 10,
    "powertcp_delay": 11,
}

lb_modes = {
    "fecmp": 0,
    "drill": 2,
    "conga": 3,
    "letflow": 6,
    "conweave": 9,
    "sflowlet": 11,
}

topo2bdp = {
    "leaf_spine_128_100G_OS2": 104000,  # 2-tier -> all 100Gbps
    "leaf_spine_16_100G_OS2": 104000,  # 2-tier (small, G1 fast-validation) -> same path depth/latency as _128
    "fat_k8_100G_OS2": 156000,  # 3-tier -> all 100Gbps
}

FLOWGEN_DEFAULT_TIME = 2.0  # see /traffic_gen/traffic_gen.py::base_t
SIM_BUILD_DIR = "build"
SIM_BINARY = os.path.join(
    SIM_BUILD_DIR, "scratch", "network-load-balance", "network-load-balance")


def reserve_output_dir(output_root, requested_id=None):
    if requested_id is not None:
        if not requested_id or any(
                character not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-"
                for character in requested_id):
            raise ValueError("--run-id may contain only letters, digits, '.', '_', and '-'")
        output_dir = os.path.join(output_root, requested_id)
        os.makedirs(output_dir)
        return requested_id, output_dir
    while True:
        config_ID = str(random.randrange(MAX_RAND_RANGE))
        output_dir = os.path.join(output_root, config_ID)
        try:
            os.makedirs(output_dir)
            return config_ID, output_dir
        except FileExistsError:
            continue


def direct_run_env():
    env = os.environ.copy()
    if sys.platform == "darwin":
        path_var = "DYLD_LIBRARY_PATH"
    elif sys.platform == "win32" or sys.platform == "cygwin":
        path_var = "PATH"
    else:
        path_var = "LD_LIBRARY_PATH"

    lib_dir = str(Path(__file__).resolve().parent / SIM_BUILD_DIR)
    current_path = env.get(path_var)
    env[path_var] = os.pathsep.join(
        [lib_dir, current_path] if current_path else [lib_dir])
    return env, path_var, lib_dir


def validate_flow_file(path, n_host, start_time, stop_time):
    """Fail fast on malformed or internally inconsistent traffic traces."""
    digest = hashlib.sha256()
    with open(path, "rb") as raw_file:
        for chunk in iter(lambda: raw_file.read(1024 * 1024), b""):
            digest.update(chunk)

    with open(path, "r") as flow_file_handle:
        header = flow_file_handle.readline()
        header_fields = header.split()
        if len(header_fields) != 1:
            raise ValueError("FLOW_FILE line 1 must contain exactly one flow count: {}".format(path))
        try:
            declared_count = int(header_fields[0])
        except ValueError as exc:
            raise ValueError("FLOW_FILE line 1 has an invalid flow count: {}".format(path)) from exc
        if declared_count < 0:
            raise ValueError("FLOW_FILE flow count must be non-negative: {}".format(path))

        row_count = 0
        previous_start = None
        for line_number, line in enumerate(flow_file_handle, start=2):
            fields = line.split()
            if len(fields) != 5:
                raise ValueError(
                    "FLOW_FILE line {} must contain exactly 5 fields, found {}: {}".format(
                        line_number, len(fields), path))
            try:
                src, dst, pg, size = map(int, fields[:4])
                flow_start = float(fields[4])
            except ValueError as exc:
                raise ValueError(
                    "FLOW_FILE line {} contains an invalid numeric field: {}".format(
                        line_number, path)) from exc

            if not (0 <= src < n_host and 0 <= dst < n_host and src != dst):
                raise ValueError(
                    "FLOW_FILE line {} has invalid endpoints src={}, dst={} for {} hosts: {}".format(
                        line_number, src, dst, n_host, path))
            if pg < 0 or size <= 0:
                raise ValueError(
                    "FLOW_FILE line {} requires pg >= 0 and size > 0: {}".format(
                        line_number, path))
            if not math.isfinite(flow_start) or not (start_time <= flow_start <= stop_time):
                raise ValueError(
                    "FLOW_FILE line {} has start time {} outside [{}, {}]: {}".format(
                        line_number, flow_start, start_time, stop_time, path))
            if previous_start is not None and flow_start < previous_start:
                raise ValueError(
                    "FLOW_FILE line {} is not ordered by start time ({} < {}): {}".format(
                        line_number, flow_start, previous_start, path))
            previous_start = flow_start
            row_count += 1

    if row_count != declared_count:
        raise ValueError(
            "FLOW_FILE declares {} flows but contains {} rows: {}".format(
                declared_count, row_count, path))

    print("Validated flow file: {} flows, sha256={}, path={}".format(
        row_count, digest.hexdigest(), path))
    return {
        "absolute_path": os.path.abspath(path),
        "flow_count": row_count,
        "sha256": digest.hexdigest(),
    }


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as input_file:
        for chunk in iter(lambda: input_file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def runtime_binary_metadata(path):
    absolute_binary = os.path.abspath(path)
    sim_env, _, build_root = direct_run_env()
    artifacts = {absolute_binary}
    if sys.platform.startswith("linux"):
        output = subprocess.check_output(
            ["ldd", absolute_binary], text=True, env=sim_env, stderr=subprocess.STDOUT)
        for line in output.splitlines():
            fields = line.strip().split()
            candidate = None
            if len(fields) >= 3 and fields[1] == "=>" and fields[2].startswith("/"):
                candidate = fields[2]
            elif fields and fields[0].startswith("/"):
                candidate = fields[0]
            if candidate and os.path.commonpath([os.path.abspath(candidate), build_root]) == build_root:
                artifacts.add(os.path.abspath(candidate))
    records = [
        {"absolute_path": artifact, "sha256": sha256_file(artifact)}
        for artifact in sorted(artifacts)
    ]
    combined = hashlib.sha256()
    for record in records:
        combined.update(os.path.basename(record["absolute_path"]).encode("utf-8"))
        combined.update(b"\0")
        combined.update(record["sha256"].encode("ascii"))
        combined.update(b"\n")
    return {
        "absolute_path": absolute_binary,
        "sha256": sha256_file(absolute_binary),
        "runtime_sha256": combined.hexdigest(),
        "runtime_artifacts": records,
    }


def git_metadata(cwd=None):
    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True, cwd=cwd).strip()
        dirty = bool(subprocess.check_output(
            ["git", "status", "--porcelain"], text=True, cwd=cwd).strip())
    except (OSError, subprocess.CalledProcessError):
        commit = "unknown"
        dirty = None
    return {"commit": commit, "dirty": dirty}


def write_json(path, payload):
    temporary = path + ".tmp"
    with open(temporary, "w") as output_file:
        json.dump(payload, output_file, indent=2, sort_keys=True)
        output_file.write("\n")
    os.replace(temporary, path)


def parse_completion_counts(output_log, fct_output):
    target_qp = None
    if os.path.exists(output_log):
        with open(output_log, "r", errors="ignore") as log_file:
            for line in log_file:
                if line.startswith("V5_TARGET_COMPLETION_COUNT"):
                    target_qp = int(line.split()[-1])

    finished_qp = 0
    finished_apps = set()
    if os.path.exists(fct_output):
        with open(fct_output, "r") as fct_file:
            for line in fct_file:
                fields = line.split()
                if len(fields) < 9:
                    continue
                finished_qp += 1
                finished_apps.add(int(fields[8]))
    return {
        "target_qp_or_chunk": target_qp,
        "finished_qp_or_chunk": finished_qp,
        "finished_apps": len(finished_apps),
        "job_membership_available": False,
    }


def validate_physical_options(args):
    if not 1 <= args.packet_payload_bytes <= 60000:
        raise ValueError('--packet-payload-bytes must be in [1, 60000]')
    if not 1 <= args.link_delay_ns <= 1000000:
        raise ValueError('--link-delay-ns must be in [1, 1000000]')
    if not 0 <= args.expected_bdp_bytes < 2**32:
        raise ValueError('--expected-bdp-bytes exceeds the QP window range')
    if not 0 <= args.buffer_bytes < 2**32:
        raise ValueError('--buffer-bytes exceeds the MMU counter range')
    data_header_bytes = 110 if args.odin_int_share_mode else 90
    if args.buffer_bytes and args.buffer_bytes <= args.packet_payload_bytes + data_header_bytes:
        raise ValueError('--buffer-bytes must exceed one complete data packet')
    if not math.isfinite(args.min_rate_mbps) or not 0 < args.min_rate_mbps <= float(args.bw) * 1000:
        raise ValueError('--min-rate-mbps must be positive and at most NIC line rate')
    ids = [] if not args.odin_log_flow_ids else [int(v) for v in args.odin_log_flow_ids.split(',')]
    if any(v < 0 for v in ids) or len(set(ids)) != len(ids):
        raise ValueError('--odin-log-flow-ids must contain unique nonnegative flow IDs')
    if ids and (args.cc != 'odin' or not args.odin_log):
        raise ValueError('--odin-log-flow-ids requires Odin logging')
    args.odin_log_flow_ids = sorted(ids)


HRLB_CROSS_DEPTH_MODES = ('rel_self', 'rel_peer_avail', 'rel_cross')
HRLB_PHASE2_OPTIONS = (
    ('dyn_depth_enable', 'HRLB_DYN_DEPTH_ENABLE', 'hrlb_dyn_depth', 0),
    ('cold_start_d1', 'HRLB_COLD_START_D1', 'hrlb_cold_start_d1', 1),
    ('tail_drain_enable', 'HRLB_TAIL_DRAIN_ENABLE', 'hrlb_tail_drain', 0),
    ('tail_int_guard', 'HRLB_TAIL_INT_GUARD', 'hrlb_tail_int_guard', 0),
    ('dyn_depth_ratio', 'HRLB_DYN_DEPTH_RATIO', 'hrlb_dyn_depth_ratio', 1.5),
    ('tail_drain_eps', 'HRLB_TAIL_DRAIN_EPS', 'hrlb_tail_drain_eps', 0.15),
    ('svc_ewma_alpha', 'HRLB_SVC_EWMA_ALPHA', 'hrlb_svc_ewma_alpha', 0.3),
    ('dyn_depth_mode', 'HRLB_DYN_DEPTH_MODE', 'hrlb_dyn_depth_mode', 'rel'),
    ('dyn_depth_rtt_mult', 'HRLB_DYN_DEPTH_RTT_MULT', 'hrlb_dyn_depth_rtt_mult', 20.0),
    ('cross_dst_ratio', 'HRLB_CROSS_DST_RATIO', 'hrlb_cross_dst_ratio', 1.2),
    ('svc_obs_mode', 'HRLB_SVC_OBS_MODE', 'hrlb_svc_obs_mode', 'svc'),
    ('tail_fast_estimator', 'HRLB_TAIL_FAST_ESTIMATOR', 'hrlb_tail_fast_estimator', 'ewma'),
)


def validate_odin_options(args):
    """Reject unsupported Odin combinations before allocating outputs or inputs."""
    real_int = args.odin_int_share_mode != 0
    seqbal = args.hrlb_policy == 'seqbal_int'
    actions = args.hrlb_dyn_depth or args.hrlb_tail_drain
    cross_depth = args.hrlb_dyn_depth_mode in HRLB_CROSS_DEPTH_MODES
    if ((not args.hrlb_cold_start_d1 and not args.hrlb_dyn_depth) or
            not math.isfinite(args.hrlb_dyn_depth_ratio) or args.hrlb_dyn_depth_ratio <= 1 or
            not math.isfinite(args.hrlb_cross_dst_ratio) or args.hrlb_cross_dst_ratio <= 1 or
            (args.hrlb_cross_dst_ratio != 1.2 and
             not (cross_depth and args.hrlb_dyn_depth and args.hrlb_policy == 'wc' and
                  not args.odin_resource_feedback)) or
            (cross_depth and (args.hrlb_svc_obs_mode != 'cqe_busy' or args.hrlb_tail_drain)) or
            not math.isfinite(args.hrlb_dyn_depth_rtt_mult) or args.hrlb_dyn_depth_rtt_mult <= 0 or
            ((args.hrlb_dyn_depth_mode != 'rel' or args.hrlb_dyn_depth_rtt_mult != 20.0) and not args.hrlb_dyn_depth) or
            (args.hrlb_svc_obs_mode != 'svc' and not actions) or
            (args.hrlb_tail_fast_estimator != 'ewma' and not args.hrlb_tail_drain) or
            not math.isfinite(args.hrlb_tail_drain_eps) or args.hrlb_tail_drain_eps < 0 or
            not 0 < args.hrlb_svc_ewma_alpha <= 1 or
            (args.hrlb_tail_int_guard and (not args.hrlb_tail_drain or args.odin_int_share_mode < 2)) or
            (actions and (not args.hrlb_enable or args.hrlb_policy != 'wc' or args.hrlb_redirect or
                          args.odin_resource_feedback or args.hrlb_depth != 2)) or
            (seqbal and (not args.hrlb_enable or args.odin_int_share_mode < 2 or args.hrlb_depth != 2))):
        raise ValueError('Invalid Phase 2 HRLB configuration')
    if args.odin_update_on_inflight and not real_int:
        raise ValueError('--odin-update-on-inflight requires extended INT')
    if args.hrlb_gate_inflight0 == 2 and not real_int:
        raise ValueError('--hrlb-gate-inflight0 2 requires extended INT ACK feedback')
    if not 0.0 <= args.odin_psi_floor < 1.0 or (args.odin_psi_floor and not real_int):
        raise ValueError('--odin-psi-floor must be in [0, 1); a nonzero floor requires extended INT')
    if (not 0.0 <= args.odin_path_align_alpha <= 0.5 or
            (args.odin_path_align_alpha and args.odin_int_share_mode < 3)):
        raise ValueError('--odin-path-align-alpha must be in [0, 0.5]; nonzero alignment requires INT mode >= 3')
    if args.odin_cc_scope != 'all' and (not real_int or not (
            args.odin_psi_floor or args.odin_path_align_alpha or args.odin_beta_mbps != 5.0)):
        raise ValueError('A non-default --odin-cc-scope requires extended INT and a non-default CC parameter')
    if args.cc != 'odin':
        if (args.odin_log or args.odin_resource_feedback or args.hrlb_enable or
                args.odin_int_share_mode or args.odin_int_audit):
            raise ValueError('--odin-log, --odin-resource-feedback, and --hrlb-enable require --cc odin')
        return
    if real_int and (not args.hrlb_enable or args.hrlb_policy not in ('wc', 'seqbal_int') or args.hrlb_redirect or
                     args.odin_resource_feedback or args.hrlb_bg_resource_feedback):
        raise ValueError('Extended INT requires ACK Odin and WC HRLB without periodic reports')
    if real_int and (args.odin_int_min_update_ns < 0 or
                     not 0 < args.odin_int_window_ns < 2**23 or
                     args.odin_int_freshness_ns <= 0 or args.odin_int_probe_interval_ns <= 0):
        raise ValueError('Invalid extended INT timing')
    for name in ('odin_eta', 'odin_gamma'):
        value = getattr(args, name)
        if not math.isfinite(value) or not 0 < value <= 1:
            raise ValueError(name + ' must be in (0, 1]')
    if not math.isfinite(args.odin_beta_mbps) or not 0 <= args.odin_beta_mbps <= 1e6:
        raise ValueError('odin_beta_mbps must be finite and in [0, 1000000]')
    if not math.isfinite(args.odin_tbo_ratio) or not 0 <= args.odin_tbo_ratio <= 1:
        raise ValueError('odin_tbo_ratio must be in [0, 1]')
    if args.hrlb_enable:
        if (args.lb != 'fecmp' or not args.v5_qp_pool or args.v5_qp_pool_size != args.hrlb_k or
                args.v5_nsub != 1 or args.v5_chunk_bytes or args.v5_estimator_enable or
                args.host_sensing_enable or args.irn or args.pfc != 1 or args.degrade_link):
            raise ValueError('HRLB requires --cc odin --lb fecmp --v5_qp_pool 1 --v5_qp_pool_size K '
                             '--v5_nsub 1 --v5_chunk_bytes 0, PFC=1, IRN=0')
        if not args.odin_resource_feedback and (
                (args.hrlb_policy not in ('uniform', 'wc') and not (seqbal and real_int)) or args.hrlb_redirect or
                (args.hrlb_gate_inflight0 and not real_int) or args.hrlb_bg_resource_feedback or
                args.odin_resource_log):
            raise ValueError('ACK HRLB requires uniform or wc with redirect, resource gate and background subscription off')
        if args.hrlb_policy in ('wc', 'seqbal_int') and args.hrlb_redirect:
            raise ValueError('WC HRLB requires --hrlb-redirect 0')
        if (args.hrlb_k < 1 or args.hrlb_chunk_bytes < 1 or args.hrlb_depth < 1 or
                not math.isfinite(args.hrlb_theta) or args.hrlb_theta <= 0 or
                not math.isfinite(args.hrlb_coord_delta_psi) or args.hrlb_coord_delta_psi < 0 or
                not math.isfinite(args.hrlb_coord_eps_t) or args.hrlb_coord_eps_t < 0 or
                not math.isfinite(args.hrlb_coord_delta_guard) or args.hrlb_coord_delta_guard < 0 or
                args.hrlb_freshness_ns < 0 or args.hrlb_coord_tail_chunks < 1 or not args.hrlb_tuple_file):
            raise ValueError('Invalid HRLB parameters or missing --hrlb-tuple-file')
    elif (args.lb != 'fecmp' or args.v5_qp_pool or args.v5_nsub != 1 or
            args.v5_chunk_bytes or args.v5_estimator_enable or args.host_sensing_enable or
            args.irn or args.pfc != 1 or args.degrade_link):
        raise ValueError('Odin v1 requires ordinary fixed-path ECMP QPs, PFC=1, IRN=0, '
                         'no pool/chunk/estimator/host sensing/link degradation')
    if args.odin_resource_feedback:
        period, window = args.odin_resource_period_ns, args.odin_resource_window_ns
        flowgen_start_ns = round(args.flowgen_start_time * 1e9)
        if ((not args.hrlb_enable and not args.odin_log) or args.odin_resource_host < 0 or
                period <= 0 or window < period or window % period or window // period > 100000 or
                args.odin_resource_delay_ns < 0 or
                args.odin_resource_start_ns < flowgen_start_ns + window):
            raise ValueError('invalid resource timing: integral window/period and start >= flowgen_start+window required')
        if not args.hrlb_enable and (args.odin_resource_start_ns - flowgen_start_ns) % period:
            raise ValueError('invalid resource timing: start must align with flowgen_start by period')
        if not args.hrlb_enable:
            try:
                destinations = [int(v) for v in args.odin_resource_destinations.split(',')]
            except ValueError as error:
                raise ValueError('resource destinations must be comma-separated host IDs') from error
            if (not destinations or len(set(destinations)) != len(destinations) or
                    any(v < 0 or v == args.odin_resource_host for v in destinations)):
                raise ValueError('invalid resource destinations')
            args.odin_resource_destinations = sorted(destinations)
        else:
            args.odin_resource_destinations = []


def main():
    # make directory if not exists
    output_root = os.path.join(os.getcwd(), "mix", "output")

    parser = argparse.ArgumentParser(description='run simulation')
    parser.add_argument('--cc', dest='cc', action='store',
                        default='dcqcn',
                        help="odin/hpcc/powertcp/powertcp_delay/dcqcn/timely/dctcp (default: dcqcn)")
    parser.add_argument('--lb', dest='lb', action='store',
                        default='fecmp', help="fecmp/pecmp/drill/conga (default: fecmp)")
    parser.add_argument('--pfc', dest='pfc', action='store',
                        type=int, default=1, help="enable PFC (default: 1)")
    parser.add_argument('--irn', dest='irn', action='store',
                        type=int, default=0, help="enable IRN (default: 0)")
    parser.add_argument('--simul_time', dest='simul_time', action='store',
                        default='0.1', help="traffic time to simulate (up to 3 seconds) (default: 0.1)")
    parser.add_argument('--buffer', dest="buffer", action='store',
                        default='9', help="the switch buffer size (MB) (default: 9)")
    parser.add_argument('--netload', dest='netload', action='store', type=int,
                        default=40, help="Network load at NIC to generate traffic (default: 40.0)")
    parser.add_argument('--bw', dest="bw", action='store',
                        default='100', help="the NIC bandwidth (Gbps) (default: 100)")
    parser.add_argument('--topo', dest='topo', action='store',
                        default='leaf_spine_128_100G', help="the name of the topology file (default: leaf_spine_128_100G_OS2)")
    parser.add_argument('--cdf', dest='cdf', action='store',
                        default='AliStorage2019', help="the name of the cdf file (default: AliStorage2019)")
    parser.add_argument('--job-file', default=None, help='Frozen S6 job membership CSV')
    parser.add_argument('--flow-file', dest='flow_file', action='store',
                        default=None, help="use an existing ConWeave flow file instead of generating one from a CDF")
    parser.add_argument('--enforce_win', dest='enforce_win', action='store',
                        type=int, default=0, help="enforce to use window scheme (default: 0)")
    parser.add_argument('--sw_monitoring_interval', dest='sw_monitoring_interval', action='store',
                        type=int, default=10000, help="interval of sampling statistics for queue status (default: 10000ns)")
    parser.add_argument('--seed', dest='seed', action='store', type=int,
                        default=1, help="NS-3 random seed recorded in the run manifest (default: 1)")
    parser.add_argument('--trace-seed', type=int, default=None,
                        help='Frozen input startup seed, independent of --seed')
    parser.add_argument('--run-id', dest='run_id', action='store', default=None,
                        help="reserve a deterministic output directory; fails if it already exists")

    # #### LINK DEGRADATION (v4) ####
    parser.add_argument('--degrade_link', dest='degrade_link', action='store', default=None,
                        help="link to degrade as 'A,B' node IDs, e.g. '128,136' (default: none)")
    parser.add_argument('--degrade_frac', dest='degrade_frac', action='store', type=float,
                        default=0.6, help="degraded effective-capacity fraction of nominal (default: 0.6)")
    parser.add_argument('--degrade_direction', dest='degrade_direction', action='store',
                        choices=('both', 'a-to-b'), default='both',
                        help="degrade both directions or only A->B (default: both)")
    parser.add_argument('--degrade_mode', dest='degrade_mode', action='store', default='static',
                        help="static / once-recovery / flap (default: static)")
    parser.add_argument('--degrade_start_us', dest='degrade_start_us', action='store', type=int,
                        default=5000, help="us after flowgen_start to begin degradation (default: 5000)")
    parser.add_argument('--flap_period_us', dest='flap_period_us', action='store', type=int,
                        default=20000, help="flap half-period in us; toggles frac<->hi each period (default: 20000)")
    parser.add_argument('--flap_frac_hi', dest='flap_frac_hi', action='store', type=float,
                        default=1.0, help="flap 'recovered' fraction (default: 1.0)")

    # #### SFLOWLET (v4) PARAMETERS ####
    parser.add_argument('--letflow_flowlet_timeout_us', dest='letflow_flowlet_timeout_us',
                        action='store', type=int, default=100,
                        help="LetFlow flowlet timeout in us (default: 100)")
    parser.add_argument('--sflowlet_weight_mode', dest='sflowlet_weight_mode', action='store',
                        default='weighted', help="sflowlet path weighting: random/weighted/wcmp (default: weighted)")
    parser.add_argument('--sflowlet_est_time_us', dest='sflowlet_est_time_us', action='store', type=int,
                        default=200, help="sflowlet residual-capacity estimator period in us (default: 200)")
    parser.add_argument('--sflowlet_ewma_beta', dest='sflowlet_ewma_beta', action='store', type=float,
                        default=1.0 / 64.0, help="EWMA weight on each valid capacity sample (default: 1/64)")
    parser.add_argument('--sflowlet_persist_windows', dest='sflowlet_persist_windows', action='store', type=int,
                        default=3, help="valid low windows required for degraded state (default: 3)")
    parser.add_argument('--sflowlet_degrade_ratio', dest='sflowlet_degrade_ratio', action='store', type=float,
                        default=0.85, help="degraded-state threshold as nominal fraction (default: 0.85)")
    parser.add_argument('--sflowlet_backlog_thresh_bytes', dest='sflowlet_backlog_thresh_bytes', action='store', type=int,
                        default=0, help="minimum queue bytes for a valid drain-rate sample (default: 0)")
    parser.add_argument('--sflowlet_flowlet_timeout_us', dest='sflowlet_flowlet_timeout_us', action='store', type=int,
                        default=100, help="sflowlet flowlet timeout in us (default: 100)")
    parser.add_argument('--sflowlet_switch_log', dest='sflowlet_switch_log', action='store', type=int,
                        default=0, help="enable flowlet switch event log for G3 (default: 0)")
    parser.add_argument('--sflowlet_ooo_log', dest='sflowlet_ooo_log', action='store', type=int,                        default=0, help="enable per-event OoO log for G3 (default: 0)")
    parser.add_argument('--v5_nsub', dest='v5_nsub', action='store', type=int,
                        default=1, help="v5: split each flow into N sub-flows over distinct sports (per-path QP pool); 1 = disabled (default: 1)")
    parser.add_argument('--v5_chunk_bytes', dest='v5_chunk_bytes', action='store', type=int,
                        default=0, help="v5 G-new-a: chunk/sub-WQE bytes; 0 disables oracle chunk mode (default: 0)")
    parser.add_argument('--v5_size_gate_bytes', dest='v5_size_gate_bytes', action='store', type=int,
                        default=104000, help="v5 G-new-a: flows smaller than this are not split (default: 104000)")
    parser.add_argument('--v5_oracle_policy', dest='v5_oracle_policy', action='store',
                        default='uniform', help="v5 G-new-a oracle policy: uniform/proportional/avoid (default: uniform)")
    parser.add_argument('--v5_policy', dest='v5_policy', action='store', default=None,
                        help="v5 policy: uniform/oracle-proportional/oracle-avoid/online-proportional/seqbalance-style/queue-ecn-binary")
    parser.add_argument('--v5_oracle_bad_spine', dest='v5_oracle_bad_spine', action='store', type=int,
                        default=0, help="v5 G-new-a: degraded spine node id for local bad-lane oracle (default: 0)")
    parser.add_argument('--v5_chunk_commit_rate_gbps', dest='v5_chunk_commit_rate_gbps', action='store', type=float,
                        default=100.0, help="v5 G-new-a: host chunk commit rate in Gbps (default: 100)")
    parser.add_argument('--v5_chunk_log', dest='v5_chunk_log', action='store', type=int,
                        default=0, help="v5 G-new-a: enable per-chunk assignment log (default: 0)")
    parser.add_argument('--v5_qp_pool', dest='v5_qp_pool', action='store', type=int,
                        default=0, help="v5 S2: reuse a fixed per-path persistent QP pool (default: 0)")
    parser.add_argument('--v5_qp_pool_size', dest='v5_qp_pool_size', action='store', type=int,
                        default=4, help="v5 S2: persistent QPs/lanes per sender-receiver pair (default: 4)")
    parser.add_argument('--v5_wqe_log', dest='v5_wqe_log', action='store', type=int,
                        default=0, help="v5 S2: log persistent WQE commit/completion events (default: 0)")
    parser.add_argument('--v5_qp_state_log', dest='v5_qp_state_log', action='store', type=int,
                        default=0, help="v5 S2: log persistent QP lifecycle and boundary state (default: 0)")
    parser.add_argument('--v5_estimator_enable', dest='v5_estimator_enable', action='store', type=int,
                        default=0, help="v5 S3: enable the local-uplink residual-capacity estimator (default: 0)")
    parser.add_argument('--v5_estimator_log', dest='v5_estimator_log', action='store', type=int,
                        default=0, help="v5 S3: log every estimator timer batch (default: 0)")
    parser.add_argument('--v5_estimator_stale_periods', dest='v5_estimator_stale_periods', action='store', type=int,
                        default=5, help="v5 S3: hold published weights after this many invalid periods (default: 5)")
    parser.add_argument('--v5_probe_period_us', dest='v5_probe_period_us', action='store', type=int,
                        default=0, help="v5 S4: recovery probe epoch in us; 0 disables probing (default: 0)")
    parser.add_argument('--v5_probe_bytes', dest='v5_probe_bytes', action='store', type=int,
                        default=0, help="v5 S4: maximum bytes assigned as one lane probe per epoch (default: 0)")
    parser.add_argument('--v5_binary_hold_us', dest='v5_binary_hold_us', action='store', type=int,
                        default=0, help="v5 S4: queue/ECN binary lane hold duration in us (default: 0)")
    parser.add_argument('--v5_seqbalance_phi_us', dest='v5_seqbalance_phi_us', action='store',
                        type=int, default=32,
                        help="v5 S5: SeqBalance-style ECN/CNP inactive duration phi in us (default: 32)")
    parser.add_argument('--host_sensing_enable', dest='host_sensing_enable', action='store',
                        type=int, default=0, help="enable the host-side path sensing experiment")
    parser.add_argument('--host_sensing_app_lanes', dest='host_sensing_app_lanes',
                        default='', help="fixed app:lane pairs, e.g. 0:0,1:1,2:2,3:3")
    parser.add_argument('--host_sensing_target_app_id', dest='host_sensing_target_app_id',
                        type=int, default=0)
    parser.add_argument('--host_sensing_target_source', dest='host_sensing_target_source',
                        type=int, default=0)
    parser.add_argument('--host_sensing_target_destination',
                        dest='host_sensing_target_destination', type=int, default=8)
    parser.add_argument('--host_sensing_target_pg', dest='host_sensing_target_pg',
                        type=int, default=3)
    parser.add_argument('--host_sensing_target_lane', dest='host_sensing_target_lane',
                        type=int, default=0)
    parser.add_argument('--host_sensing_truth_link', dest='host_sensing_truth_link',
                        default='16,18', help="source-ToR truth link as A,B node IDs")
    parser.add_argument('--host_sensing_nominal_rate_gbps',
                        dest='host_sensing_nominal_rate_gbps', type=float, default=100.0)
    parser.add_argument('--host_sensing_delivery_window_us',
                        dest='host_sensing_delivery_window_us', type=int, default=200)
    parser.add_argument('--host_sensing_ewma_beta', dest='host_sensing_ewma_beta',
                        type=float, default=0.25)
    parser.add_argument('--host_sensing_probe_bytes', dest='host_sensing_probe_bytes',
                        type=int, default=4096)
    parser.add_argument('--host_sensing_probe_period_us',
                        dest='host_sensing_probe_period_us', type=int, default=200)
    parser.add_argument('--host_sensing_probe_timeout_us',
                        dest='host_sensing_probe_timeout_us', type=int, default=1000)
    parser.add_argument('--host_sensing_warmup_us', dest='host_sensing_warmup_us',
                        type=int, default=5000)
    parser.add_argument('--host_sensing_min_baseline_samples',
                        dest='host_sensing_min_baseline_samples', type=int, default=20)
    parser.add_argument('--native_qp_mechanism_log', type=int, choices=(0, 1), default=0)
    parser.add_argument('--native-group-service-log', type=int, choices=(0, 1), default=0,
                        help='Optional cumulative switch arrival/service counters by source and destination')
    parser.add_argument('--conweave_causal_trace', type=int, choices=(0, 1), default=0,
                        help='opt-in full cross-ToR packet/VOQ causal trace (large output; default off)')
    parser.add_argument('--native_resource_log', type=int, choices=(0, 1), default=0,
                        help='log native QP lifecycle, NIC/MMU resources and PFC intervals')
    parser.add_argument('--monitor_until_complete', type=int, choices=(0, 1), default=0,
                        help='retain periodic observations until simulation termination')
    parser.add_argument('--native_diag_log', dest='native_diag_log', action='store', type=int,
                        default=0,
                        help="enable native LB path counters and event diagnostics (default: 0)")
    parser.add_argument('--native_diag_interval_ns', dest='native_diag_interval_ns',
                        action='store', type=int, default=10000,
                        help="native LB path-counter sampling interval in ns (default: 10000)")

    # #### CONWEAVE PARAMETERS ####
    # parser.add_argument('--cwh_extra_reply_deadline', dest='cwh_extra_reply_deadline', action='store',
    #                     type=int, default=4, help="extra-timeout, where reply_deadline = base-RTT + extra-timeout (default: 4us)")
    # parser.add_argument('--cwh_path_pause_time', dest='cwh_path_pause_time', action='store',
    #                     type=int, default=16, help="Time to pause the path with ECN feedback (default: 8us")
    # parser.add_argument('--cwh_extra_voq_flush_time', dest='cwh_extra_voq_flush_time', action='store',
    #                     type=int, default=16, help="Extra VOQ Flush Time (default: 8us for IRN)")
    # parser.add_argument('--cwh_default_voq_waiting_time', dest='cwh_default_voq_waiting_time', action='store',
    #                     type=int, default=400, help="Default VOQ Waiting Time (default: 400us)")
    # parser.add_argument('--cwh_tx_expiry_time', dest='cwh_tx_expiry_time', action='store',
    #                     type=int, default=1000, help="timeout value of ConWeave Tx for CLEAR signal (default: 1000us)")

    parser.add_argument('--odin-eta', type=float, default=0.95)
    parser.add_argument('--odin-gamma', type=float, default=0.1)
    parser.add_argument('--odin-beta-mbps', type=float, default=5.0)
    parser.add_argument('--odin-psi-floor', type=float, default=0.0)
    parser.add_argument('--odin-path-align-alpha', type=float, default=0.0)
    parser.add_argument('--odin-cc-scope', choices=('all', 'fg_only', 'bg_only'), default='all')
    parser.add_argument('--odin-tbo-ratio', type=float, default=1.0 / 16)
    parser.add_argument('--odin-log', type=int, choices=(0, 1), default=0)
    parser.add_argument('--odin-resource-feedback', type=int, choices=(0, 1), default=0,
                        help='Experimental ideal resource reports; zero wire overhead')
    parser.add_argument('--odin-resource-log', type=int, choices=(0, 1), default=None,
                        help='Write .resources.csv (defaults to --odin-log)')
    parser.add_argument('--odin-resource-host', type=int, default=0)
    parser.add_argument('--odin-resource-destinations', default='1,2')
    parser.add_argument('--odin-int-share-mode', type=int, choices=range(5), default=0)
    parser.add_argument('--odin-update-on-inflight', type=int, choices=(0, 1), default=0)
    parser.add_argument('--odin-int-min-update-ns', type=int, default=8000)
    parser.add_argument('--odin-int-window-ns', type=int, default=8000)
    parser.add_argument('--odin-int-freshness-ns', type=int, default=16000)
    parser.add_argument('--odin-int-probe-interval-ns', type=int, default=16000)
    parser.add_argument('--odin-int-audit', action='store_true')
    parser.add_argument('--odin-resource-period-ns', type=int, default=8000)
    parser.add_argument('--odin-resource-window-ns', type=int, default=32000)
    parser.add_argument('--odin-resource-delay-ns', type=int, default=2000)
    parser.add_argument('--odin-resource-start-ns', type=int, default=2001000000)
    parser.add_argument('--flowgen-start-time', type=float, default=FLOWGEN_DEFAULT_TIME)
    parser.add_argument('--hrlb-enable', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-policy', choices=('uniform', 'redirect', 'coord', 'wc', 'seqbal_int'), default='uniform')
    parser.add_argument('--hrlb-redirect', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-k', type=int, default=4)
    parser.add_argument('--hrlb-chunk-bytes', type=int, default=64000)
    parser.add_argument('--hrlb-depth', type=int, default=2)
    parser.add_argument('--hrlb-dyn-depth', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-cold-start-d1', type=int, choices=(0, 1), default=1)
    parser.add_argument('--hrlb-tail-drain', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-tail-int-guard', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-dyn-depth-ratio', type=float, default=1.5)
    parser.add_argument('--hrlb-dyn-depth-mode',
                        choices=('rel', 'cold_only', 'rtt_abs', *HRLB_CROSS_DEPTH_MODES, 'hybrid'), default='rel')
    parser.add_argument('--hrlb-dyn-depth-rtt-mult', type=float, default=20.0)
    parser.add_argument('--hrlb-cross-dst-ratio', type=float, default=1.2)
    parser.add_argument('--hrlb-svc-obs-mode', choices=('svc', 'cqe_busy'), default='svc')
    parser.add_argument('--hrlb-tail-fast-estimator', choices=('ewma', 'min_ewma_last'), default='ewma')
    parser.add_argument('--hrlb-tail-drain-eps', type=float, default=0.15)
    parser.add_argument('--hrlb-svc-ewma-alpha', type=float, default=0.3)
    parser.add_argument('--hrlb-theta', type=float, default=1.0)
    parser.add_argument('--hrlb-freshness-ns', type=int, default=16000)
    parser.add_argument('--hrlb-mapping-version', type=int, default=1)
    parser.add_argument('--hrlb-decision-log', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-gate-inflight0', type=int, choices=(0, 1, 2), default=0)
    parser.add_argument('--hrlb-bg-resource-feedback', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-lb-score-scope', choices=('auto', 'full', 'divergent'), default='auto')
    parser.add_argument('--hrlb-coord-delta-psi', type=float, default=0.10)
    parser.add_argument('--hrlb-coord-eps-t', type=float, default=0.25)
    parser.add_argument('--hrlb-coord-delta-guard', type=float, default=0.05)
    parser.add_argument('--hrlb-coord-tail-mode', choices=('off', 'all', 'drain'), default='all')
    parser.add_argument('--hrlb-coord-tail-chunks', type=int, default=8)
    parser.add_argument('--hrlb-coord-tail-break', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-coord-healthy-guard', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-decision-dedup', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-monitor-full-window', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-audit-log', type=int, choices=(0, 1), default=0)
    parser.add_argument('--hrlb-tuple-file', default=None)
    parser.add_argument('--packet-payload-bytes', type=int, default=1000)
    parser.add_argument('--link-delay-ns', type=int, default=1000)
    parser.add_argument('--expected-bdp-bytes', type=int, default=0,
                        help='Expected path BDP for a topology outside the legacy registry')
    parser.add_argument('--buffer-bytes', type=int, default=0,
                        help='Exact byte capacity; zero retains the legacy --buffer MiB setting')
    parser.add_argument('--min-rate-mbps', type=float, default=100.0)
    parser.add_argument('--u-target', type=float, default=None,
                        help='Override U_TARGET for INT-based CC (default: 0.95)')
    parser.add_argument('--global-t', type=int, choices=[0, 1], default=None,
                        help='Override GLOBAL_T (default: 0 for odin, 1 otherwise)')
    parser.add_argument('--powertcp-gamma', type=float, default=-1.0,
                        help='PowerTCP EWMA damping gamma (<0 uses 0.9 for INT, 0.7 for delay)')
    parser.add_argument('--powertcp-ai-mbps', type=float, default=150.0,
                        help='PowerTCP additive increase rate in Mbps (default: 150.0)')
    parser.add_argument('--odin-log-flow-ids', default='',
                        help='Optional comma-separated flow IDs; empty logs all QPs')
    parser.add_argument('--prepare-only', action='store_true',
                        help='Write config and manifest, without starting NS-3')
    args = parser.parse_args()
    validate_physical_options(args)
    validate_odin_options(args)
    if args.cc not in cc_modes:
        raise ValueError("Unsupported --cc: {}".format(args.cc))
    if args.u_target is not None and (not math.isfinite(args.u_target) or not 0 < args.u_target <= 1):
        raise ValueError('--u-target must be in (0, 1]')
    if not math.isfinite(args.powertcp_ai_mbps) or args.powertcp_ai_mbps < 0:
        raise ValueError('--powertcp-ai-mbps must be finite and >= 0')
    if not math.isfinite(args.powertcp_gamma) or (args.powertcp_gamma >= 0 and not 0 < args.powertcp_gamma <= 1):
        raise ValueError('--powertcp-gamma must be <0 (auto) or in (0, 1]')
    if args.cc not in ('powertcp', 'powertcp_delay') and (
            args.powertcp_gamma >= 0 or args.powertcp_ai_mbps != 150.0):
        raise ValueError('--powertcp-gamma and --powertcp-ai-mbps require --cc powertcp or powertcp_delay')
    if not os.path.exists(output_root):
        os.makedirs(output_root, exist_ok=True)
    if args.job_file and not args.flow_file:
        raise ValueError("--job-file requires explicit --flow-file")

    # input parameters
    cc_mode = cc_modes[args.cc]
    lb_mode = lb_modes[args.lb]
    enabled_pfc = int(args.pfc)
    enabled_irn = int(args.irn)
    bw = int(args.bw)
    buffer = args.buffer
    topo = args.topo
    enforce_win = args.enforce_win
    cdf = args.cdf
    flowgen_start_time = args.flowgen_start_time  # default: 2.0
    flowgen_stop_time = flowgen_start_time + \
        float(args.simul_time)  # default: 2.0
    sw_monitoring_interval = int(args.sw_monitoring_interval)

    # build LINK_DEGRADE event string (v4): "<n_events> [t_us A B frac]*"
    # times are us AFTER flowgen_start; static = 1 event, flap = alternating frac/hi events.
    link_degrade_direction = args.degrade_direction.upper().replace('-', '_')
    link_degrade = "0"
    if args.degrade_link:
        A, B = [int(x) for x in args.degrade_link.split(",")]
        simul_us = int(float(args.simul_time) * 1e6)
        events = []
        if args.degrade_mode == "static":
            events.append((args.degrade_start_us, A, B, args.degrade_frac))
        elif args.degrade_mode == "once-recovery":
            events.append((args.degrade_start_us, A, B, args.degrade_frac))
            recovery_time = args.degrade_start_us + args.flap_period_us
            if recovery_time >= simul_us:
                raise Exception("CONFIG ERROR: once-recovery event is outside simulation horizon")
            events.append((recovery_time, A, B, args.flap_frac_hi))
        elif args.degrade_mode == "flap":
            t = args.degrade_start_us
            lo = True  # start degraded
            while t < simul_us:
                frac = args.degrade_frac if lo else args.flap_frac_hi
                events.append((t, A, B, frac))
                t += args.flap_period_us
                lo = not lo
        else:
            raise Exception("CONFIG ERROR : unknown --degrade_mode {}".format(args.degrade_mode))
        link_degrade = "{} ".format(len(events)) + " ".join(
            "{} {} {} {}".format(t, a, b, f) for (t, a, b, f) in events)
        print("LINK_DEGRADE = {}".format(link_degrade))

    # sflowlet path-weighting mode: name -> int (0=RANDOM,1=WEIGHTED,2=WCMP)
    sflowlet_weight_modes = {"random": 0, "weighted": 1, "wcmp": 2}
    if args.sflowlet_weight_mode not in sflowlet_weight_modes:
        raise Exception("CONFIG ERROR : unknown --sflowlet_weight_mode {}".format(
            args.sflowlet_weight_mode))
    sflowlet_weight_mode = sflowlet_weight_modes[args.sflowlet_weight_mode]
    v5_oracle_policies = {"uniform", "proportional", "avoid"}
    if args.v5_oracle_policy not in v5_oracle_policies:
        raise Exception("CONFIG ERROR : unknown --v5_oracle_policy {}".format(
            args.v5_oracle_policy))
    legacy_policy_map = {
        "uniform": "uniform",
        "proportional": "oracle-proportional",
        "avoid": "oracle-avoid",
    }
    v5_policy = args.v5_policy or legacy_policy_map[args.v5_oracle_policy]
    v5_policies = {
        "uniform", "oracle-proportional", "oracle-avoid", "online-proportional",
        "queue-ecn-binary", "seqbalance-style",
    }
    if v5_policy not in v5_policies:
        raise Exception("CONFIG ERROR : unknown --v5_policy {}".format(v5_policy))
    if args.sflowlet_est_time_us <= 0:
        raise Exception("CONFIG ERROR : --sflowlet_est_time_us must be > 0")
    if not 0.0 < args.sflowlet_ewma_beta <= 1.0:
        raise Exception("CONFIG ERROR : --sflowlet_ewma_beta must be in (0,1]")
    if args.sflowlet_persist_windows < 1:
        raise Exception("CONFIG ERROR : --sflowlet_persist_windows must be >= 1")
    if not 0.0 < args.sflowlet_degrade_ratio <= 1.0:
        raise Exception("CONFIG ERROR : --sflowlet_degrade_ratio must be in (0,1]")
    if args.sflowlet_backlog_thresh_bytes < 0:
        raise Exception("CONFIG ERROR : --sflowlet_backlog_thresh_bytes must be >= 0")
    if args.v5_estimator_enable not in (0, 1) or args.v5_estimator_log not in (0, 1):
        raise Exception("CONFIG ERROR : estimator enable/log must be 0 or 1")
    if args.v5_estimator_stale_periods < 1:
        raise Exception("CONFIG ERROR : --v5_estimator_stale_periods must be >= 1")
    if args.v5_probe_period_us < 0 or args.v5_probe_bytes < 0:
        raise Exception("CONFIG ERROR : S4 probe period/bytes must be >= 0")
    if (args.v5_probe_period_us == 0) != (args.v5_probe_bytes == 0):
        raise Exception(
            "CONFIG ERROR : --v5_probe_period_us and --v5_probe_bytes must both be zero or both be positive")
    if args.v5_probe_period_us and not args.v5_estimator_enable:
        raise Exception("CONFIG ERROR : S4 recovery probe parameters require --v5_estimator_enable 1")
    if args.v5_binary_hold_us < 0:
        raise Exception("CONFIG ERROR : --v5_binary_hold_us must be >= 0")
    if v5_policy == "queue-ecn-binary" and args.v5_binary_hold_us == 0:
        raise Exception("CONFIG ERROR : queue-ecn-binary requires --v5_binary_hold_us > 0")
    if args.v5_seqbalance_phi_us <= 0:
        raise Exception("CONFIG ERROR : --v5_seqbalance_phi_us must be > 0")
    if args.native_diag_log not in (0, 1):
        raise Exception("CONFIG ERROR : --native_diag_log must be 0 or 1")
    if args.native_diag_interval_ns <= 0:
        raise Exception("CONFIG ERROR : --native_diag_interval_ns must be > 0")
    if args.native_diag_log and args.lb not in {"fecmp", "conga", "letflow", "conweave"}:
        raise Exception("CONFIG ERROR : native diagnostics require fecmp, conga, letflow, or conweave")
    if args.native_qp_mechanism_log and not args.native_resource_log:
        raise ValueError('native QP mechanism logging requires --native_resource_log 1')
    if args.native_group_service_log and not args.native_resource_log:
        raise ValueError('group service logging requires --native_resource_log 1')
    if args.conweave_causal_trace and (args.lb != 'conweave' or args.v5_qp_pool or
                                      args.v5_nsub != 1 or args.v5_chunk_bytes):
        raise ValueError('ConWeave causal trace requires native ConWeave without v5 pool/chunks')
    if args.native_resource_log and (args.lb not in {"fecmp", "conga", "letflow", "conweave"} or
                                     (args.v5_qp_pool and not args.hrlb_enable) or
                                     args.v5_nsub != 1 or args.v5_chunk_bytes):
        raise ValueError("native resources require one native QP per input row, without v5 pool/chunks")
    if args.native_diag_log and args.v5_qp_pool:
        raise Exception("CONFIG ERROR : native diagnostics require the native non-v5 substrate")
    if v5_policy in {"online-proportional", "queue-ecn-binary"} and not args.v5_estimator_enable:
        raise Exception(
            "CONFIG ERROR : online-proportional and queue-ecn-binary require --v5_estimator_enable 1")
    if args.v5_estimator_log and not args.v5_estimator_enable:
        raise Exception("CONFIG ERROR : --v5_estimator_log 1 requires --v5_estimator_enable 1")
    if args.v5_chunk_bytes < 0:
        raise Exception("CONFIG ERROR : --v5_chunk_bytes must be >= 0")
    if args.v5_size_gate_bytes < 0:
        raise Exception("CONFIG ERROR : --v5_size_gate_bytes must be >= 0")
    if args.v5_chunk_commit_rate_gbps <= 0:
        raise Exception("CONFIG ERROR : --v5_chunk_commit_rate_gbps must be > 0")
    if args.v5_qp_pool not in (0, 1):
        raise Exception("CONFIG ERROR : --v5_qp_pool must be 0 or 1")
    if args.v5_qp_pool_size < 1:
        raise Exception("CONFIG ERROR : --v5_qp_pool_size must be >= 1")
    if args.v5_qp_pool and not args.hrlb_enable and args.v5_qp_pool_size != args.v5_nsub:
        raise Exception("CONFIG ERROR : persistent pool currently requires --v5_qp_pool_size == --v5_nsub")
    if v5_policy in {"online-proportional", "queue-ecn-binary", "seqbalance-style"} and (
            args.lb != "letflow" or not args.v5_qp_pool or args.v5_chunk_bytes <= 0):
        raise Exception(
            "CONFIG ERROR : online/binary policies require --lb letflow, --v5_qp_pool 1, and --v5_chunk_bytes > 0")
    if args.v5_wqe_log not in (0, 1) or args.v5_qp_state_log not in (0, 1):
        raise Exception("CONFIG ERROR : --v5_wqe_log and --v5_qp_state_log must be 0 or 1")
    if (args.v5_wqe_log or args.v5_qp_state_log) and not args.v5_qp_pool:
        raise Exception("CONFIG ERROR : S2 WQE/QP logs require --v5_qp_pool 1")

    if args.host_sensing_enable not in (0, 1):
        raise Exception("CONFIG ERROR: --host_sensing_enable must be 0 or 1")
    app_lane_pairs = []
    if args.host_sensing_app_lanes:
        for pair in args.host_sensing_app_lanes.split(','):
            fields = pair.split(':')
            if len(fields) != 2:
                raise Exception("CONFIG ERROR: malformed host app:lane pair {}".format(pair))
            app_id, lane = (int(value) for value in fields)
            if app_id < 0 or lane < 0 or lane >= args.v5_qp_pool_size:
                raise Exception("CONFIG ERROR: invalid host app:lane pair {}".format(pair))
            app_lane_pairs.append((app_id, lane))
    if len({app_id for app_id, _ in app_lane_pairs}) != len(app_lane_pairs):
        raise Exception("CONFIG ERROR: duplicate app in --host_sensing_app_lanes")
    if args.host_sensing_enable:
        if (args.lb != "letflow" or not args.v5_qp_pool or
                args.v5_qp_pool_size != 4 or args.v5_nsub != 4 or
                args.v5_chunk_bytes != 65536):
            raise Exception(
                "CONFIG ERROR: host sensing requires LetFlow and a four-lane v5 QP pool "
                "with 65536-byte WQEs")
        if not args.v5_wqe_log or not args.v5_qp_state_log or not args.sflowlet_ooo_log:
            raise Exception(
                "CONFIG ERROR: host sensing requires WQE, QP-state, and OoO event logs")
        if not app_lane_pairs:
            raise Exception("CONFIG ERROR: host sensing requires fixed app:lane mappings")
        if dict(app_lane_pairs).get(args.host_sensing_target_app_id) != args.host_sensing_target_lane:
            raise Exception("CONFIG ERROR: target app mapping must equal target lane")
        if (args.host_sensing_delivery_window_us <= 0 or
                not 0.0 < args.host_sensing_ewma_beta <= 1.0 or
                args.host_sensing_probe_bytes <= 0 or
                args.host_sensing_probe_period_us <= 0 or
                args.host_sensing_probe_timeout_us <= 0 or
                args.host_sensing_warmup_us <= 0 or
                args.host_sensing_min_baseline_samples <= 0 or
                args.host_sensing_nominal_rate_gbps <= 0.0):
            raise Exception("CONFIG ERROR: invalid host sensing estimator/probe parameter")
    host_sensing_app_lanes = "{}{}".format(
        len(app_lane_pairs),
        "" if not app_lane_pairs else " " + " ".join(
            "{} {}".format(app_id, lane) for app_id, lane in app_lane_pairs))
    truth_link_fields = args.host_sensing_truth_link.split(',')
    if len(truth_link_fields) != 2:
        raise Exception("CONFIG ERROR: --host_sensing_truth_link must be A,B")
    host_sensing_truth_node_a, host_sensing_truth_node_b = (
        int(value) for value in truth_link_fields)
    host_sensing_nominal_rate_bps = round(args.host_sensing_nominal_rate_gbps * 1e9)

    # get over-subscription ratio from topoogy name

    netload = args.netload
    oversub = int(topo.replace("\n", "").split("OS")[-1].replace(".txt", ""))
    assert (int(args.netload) % oversub == 0)
    hostload = int(args.netload) / oversub
    assert (hostload > 0)

    # Sanity checks
    if (args.cc == "timely" or args.cc == "hpcc") and args.lb == "conweave":
        raise Exception(
            "CONFIG ERROR : ConWeave currently does not support RTT-based protocols. Plz modify its logic accordingly.")
    if enabled_irn == 1 and enabled_pfc == 1:
        raise Exception(
            "CONFIG ERROR : If IRN is turn-on, then you should turn off PFC (for better perforamnce).")
    if enabled_irn == 0 and enabled_pfc == 0:
        raise Exception(
            "CONFIG ERROR : Either IRN or PFC should be true (at least one).")
    if float(args.simul_time) < 0.005:
        raise Exception("CONFIG ERROR : Runtime must be larger than 5ms (= warmup interval).")

    # sniff number of servers
    with open("config/{topo}.txt".format(topo=args.topo), 'r') as f_topo:
        line = f_topo.readline().split(" ")
        n_host = int(line[0]) - int(line[1])

    assert (hostload >= 0 and hostload < 100)
    if args.flow_file:
        flow_file = os.path.abspath(args.flow_file)
        if not exists(flow_file):
            raise FileNotFoundError(flow_file)
        flow = os.path.splitext(os.path.basename(flow_file))[0]
        print("Using existing flow file: {}".format(flow_file))
    else:
        flow = "L_{load:.2f}_CDF_{cdf}_N_{n_host}_T_{time}ms_B_{bw}_flow".format(
            load=hostload, cdf=args.cdf, n_host=n_host, time=int(float(args.simul_time)*1000), bw=bw)
        flow_file = "config/" + flow + ".txt"

        # check the file exists
        if (exists(os.getcwd() + "/" + flow_file)):
            print("Input traffic file with load:{load:.2f}, cdf:{cdf}, n_host:{n_host} already exists".format(
                load=hostload, cdf=cdf, n_host=n_host))
        else:  # make the input traffic file
            print("Generate a input traffic file...")
            print("python ./traffic_gen/traffic_gen.py -c {cdf} -n {n_host} -l {load} -b {bw} -t {time} -o {output}".format(
                cdf=os.getcwd() + "/../traffic_gen/" + args.cdf + ".txt",
                n_host=n_host,
                load=hostload / 100.0,
                bw=args.bw + "G",
                time=args.simul_time,
                output=os.getcwd() + "/" + flow_file))

            os.system("python ./traffic_gen/traffic_gen.py -c {cdf} -n {n_host} -l {load} -b {bw} -t {time} -o {output}".format(
                cdf=os.getcwd() + "/traffic_gen/" + args.cdf + ".txt",
                n_host=n_host,
                load=hostload / 100.0,
                bw=args.bw + "G",
                time=args.simul_time,
                output=os.getcwd() + "/" + flow_file))

    trace_metadata = validate_flow_file(
        flow_file, n_host, flowgen_start_time, flowgen_stop_time)
    if args.odin_log_flow_ids and args.odin_log_flow_ids[-1] >= trace_metadata['flow_count']:
        raise ValueError('Selected Odin flow ID is outside the frozen input')

    job_metadata = None
    if args.job_file:
        if not args.flow_file:
            raise ValueError("--job-file requires explicit --flow-file")
        _, _, job_metadata = read_inputs(flow_file, args.job_file)

    # sanity check - bandwidth
    with open("config/{topo}.txt".format(topo=args.topo), 'r') as f_topo:
        first_line = f_topo.readline().split(" ")
        n_host = int(first_line[0]) - int(first_line[1])
        n_link = int(first_line[2])
        i = 0
        for line in f_topo.readlines()[1:]:
            i += 1
            if (i > n_link):
                break
            parsed = line.split(" ")
            if len(parsed) > 2 and (int(parsed[0]) < n_host or int(parsed[1]) < n_host):
                assert (int(parsed[2].replace("Gbps", "")) == int(bw))
    print("All NIC bandwidth is {bw}Gbps".format(bw=bw))

    ##################################################################
    ##########              ConWeave parameters             ##########
    ##################################################################
    if (lb_mode == 9):
        cwh_extra_reply_deadline = 4  # 4us, NOTE: this is "extra" term to base RTT
        cwh_path_pause_time = 16  # 8us (K_min) or 16us

        if "leaf_spine" in topo:  # 2-tier
            cwh_extra_voq_flush_time = 16
            cwh_default_voq_waiting_time = 200
            cwh_tx_expiry_time = 300  # 300us
        elif "fat" in topo and enabled_pfc == 0 and enabled_irn == 1:  # 3-tier, IRN
            cwh_extra_voq_flush_time = 16
            cwh_default_voq_waiting_time = 300
            cwh_tx_expiry_time = 1000  # 1ms
        elif "fat" in topo and enabled_pfc == 1 and enabled_irn == 0:  # 3-tier, Lossless
            cwh_extra_voq_flush_time = 64
            cwh_default_voq_waiting_time = 600
            cwh_tx_expiry_time = 1000  # 1ms
        else:
            raise Exception(
                "Unsupported ConWeave Parameter Setup")
    else:
        #### CONWEAVE PARAMETERS (DUMMY) ####
        cwh_extra_reply_deadline = 4
        cwh_path_pause_time = 16
        cwh_extra_voq_flush_time = 64
        cwh_default_voq_waiting_time = 400
        cwh_tx_expiry_time = 1000

    ##################################################################

    # atomically reserve the output directory for this run
    config_ID, output_dir = reserve_output_dir(output_root, args.run_id)
    print("The new directory is created  - {}/".format(output_dir))

    config_name = os.path.join(output_dir, "config.txt")
    print("Config filename:{}".format(config_name))

    # By default, DCQCN uses no window (rate-based).
    has_win = 0
    var_win = 0
    if (cc_mode in (3, 8, 9, 10, 11) or enforce_win == 1):  # HPCC/DCTCP/Odin/PowerTCP or enforcement
        has_win = 1
        var_win = 1
        if enforce_win == 1:
            print("### INFO: Enforced to use window scheme! ###")

    # Keep generated history inside this run's ignored output directory. Writing
    # tracked mix/.history would change Git provenance during every clean run.
    history_path = os.path.join(output_dir, "history.log")
    simulday = datetime.now().strftime("%m/%d/%y")
    with open(history_path, "a") as history:
        history.write("{simulday},{config_ID},{cc_mode},{lb_mode},{cwh_tx_expiry_time},{cwh_extra_reply_deadline},{cwh_path_pause_time},{cwh_extra_voq_flush_time},{cwh_default_voq_waiting_time},{pfc},{irn},{has_win},{var_win},{topo},{bw},{cdf},{load},{time}\n".format(
            simulday=simulday,
            config_ID=config_ID,
            cc_mode=cc_mode,
            lb_mode=lb_mode,
            cwh_tx_expiry_time=cwh_tx_expiry_time,
            cwh_extra_reply_deadline=cwh_extra_reply_deadline,
            cwh_path_pause_time=cwh_path_pause_time,
            cwh_extra_voq_flush_time=cwh_extra_voq_flush_time,
            cwh_default_voq_waiting_time=cwh_default_voq_waiting_time,
            pfc=enabled_pfc,
            irn=enabled_irn,
            has_win=has_win,
            var_win=var_win,
            topo=topo,
            bw=bw,
            cdf=cdf,
            load=netload,
            time=args.simul_time,
        ))

    # 1 BDP calculation
    if not args.expected_bdp_bytes and topo not in topo2bdp:
        raise ValueError('Unknown topology: provide --expected-bdp-bytes')
    bdp = args.expected_bdp_bytes or int(topo2bdp[topo])
    print("1BDP = {}".format(bdp))

    # DCQCN parameters (NOTE: HPCC's 400KB/1600KB is too large, although used in Microsoft)
    kmax_map = "6 %d %d %d %d %d %d %d %d %d %d %d %d" % (
        bw*200000000, 400, bw*500000000, 400, bw*1000000000, 400, bw*2*1000000000, 400, bw*2500000000, 400, bw*4*1000000000, 400)
    kmin_map = "6 %d %d %d %d %d %d %d %d %d %d %d %d" % (
        bw*200000000, 100, bw*500000000, 100, bw*1000000000, 100, bw*2*1000000000, 100, bw*2500000000, 100, bw*4*1000000000, 100)
    pmax_map = "6 %d %.2f %d %.2f %d %.2f %d %.2f %d %.2f %d %.2f" % (
        bw*200000000, 0.2, bw*500000000, 0.2, bw*1000000000, 0.2, bw*2*1000000000, 0.2, bw*2500000000, 0.2, bw*4*1000000000, 0.2)

    # queue monitoring
    qlen_mon_start = flowgen_start_time
    qlen_mon_end = flowgen_stop_time

    if cc_mode in (1, 9):  # Existing DCQCN template plus explicit Odin configuration
        ai = 10 * bw / 25
        hai = 25 * bw / 25
        dctcp_ai = 1000
        fast_react = 0
        mi = 0
        int_multi = 1
        ewma_gain = 0.00390625
    elif cc_mode in (3, 10, 11):  # HPCC / PowerTCP (INT) / theta-PowerTCP (delay)
        ai = 50 * bw / 100
        hai = 100 * bw / 100
        dctcp_ai = 1000
        fast_react = 1
        mi = 5
        int_multi = 1
        ewma_gain = 0.00390625
    elif cc_mode == 7:  # TIMELY
        ai = 10 * bw / 25
        hai = 25 * bw / 25
        dctcp_ai = 1000
        fast_react = 1
        mi = 0
        int_multi = 1
        ewma_gain = 0.00390625
    elif cc_mode == 8:  # DCTCP
        ai = 10 * bw / 25
        hai = 25 * bw / 25
        dctcp_ai = 1000
        fast_react = 0
        mi = 0
        int_multi = 1
        ewma_gain = 0.0625
    else:
        raise ValueError("Configuration generation is not implemented for cc:{}".format(args.cc))

    config = config_template.format(id=config_ID, topo=topo, flow_file=flow_file,
                                    qlen_mon_start=qlen_mon_start, qlen_mon_end=qlen_mon_end, flowgen_start_time=flowgen_start_time,
                                    flowgen_stop_time=flowgen_stop_time, sw_monitoring_interval=sw_monitoring_interval,
                                    load=netload, buffer_size=buffer, lb_mode=lb_mode, cwh_tx_expiry_time=cwh_tx_expiry_time,
                                    cwh_extra_reply_deadline=cwh_extra_reply_deadline, cwh_default_voq_waiting_time=cwh_default_voq_waiting_time,
                                    cwh_path_pause_time=cwh_path_pause_time, cwh_extra_voq_flush_time=cwh_extra_voq_flush_time,
                                    enabled_pfc=enabled_pfc, enabled_irn=enabled_irn,
                                    cc_mode=cc_mode,
                                    ai=ai, hai=hai, dctcp_ai=dctcp_ai,
                                    has_win=has_win, var_win=var_win,
                                    fast_react=fast_react, mi=mi, int_multi=int_multi, ewma_gain=ewma_gain,
                                    kmax_map=kmax_map, kmin_map=kmin_map, pmax_map=pmax_map,
                                    link_degrade=link_degrade,
                                    link_degrade_direction=link_degrade_direction,
                                    letflow_flowlet_timeout_us=args.letflow_flowlet_timeout_us,
                                    sflowlet_weight_mode=sflowlet_weight_mode,
                                    sflowlet_est_time_us=args.sflowlet_est_time_us,
                                    sflowlet_ewma_beta=args.sflowlet_ewma_beta,
                                    sflowlet_persist_windows=args.sflowlet_persist_windows,
                                    sflowlet_degrade_ratio=args.sflowlet_degrade_ratio,
                                    sflowlet_backlog_thresh_bytes=args.sflowlet_backlog_thresh_bytes,
                                    sflowlet_flowlet_timeout_us=args.sflowlet_flowlet_timeout_us,
                                    sflowlet_switch_log=args.sflowlet_switch_log,
                                    sflowlet_ooo_log=args.sflowlet_ooo_log,
                                    v5_nsub=args.v5_nsub,
                                    v5_chunk_bytes=args.v5_chunk_bytes,
                                    v5_size_gate_bytes=args.v5_size_gate_bytes,
                                    v5_oracle_policy=args.v5_oracle_policy,
                                    v5_policy=v5_policy,
                                    v5_oracle_bad_spine=args.v5_oracle_bad_spine,
                                    v5_chunk_commit_rate_gbps=args.v5_chunk_commit_rate_gbps,
                                    v5_chunk_log=args.v5_chunk_log,
                                    v5_qp_pool=args.v5_qp_pool,
                                    v5_qp_pool_size=args.v5_qp_pool_size,
                                    v5_wqe_log=args.v5_wqe_log,
                                    v5_qp_state_log=args.v5_qp_state_log,
                                    v5_estimator_enable=args.v5_estimator_enable,
                                    v5_estimator_log=args.v5_estimator_log,
                                    v5_estimator_stale_periods=args.v5_estimator_stale_periods,
                                    v5_probe_period_us=args.v5_probe_period_us,
                                    v5_probe_bytes=args.v5_probe_bytes,
                                    v5_binary_hold_us=args.v5_binary_hold_us,
                                    v5_seqbalance_phi_us=args.v5_seqbalance_phi_us,
                                    host_sensing_enable=args.host_sensing_enable,
                                    host_sensing_app_lanes=host_sensing_app_lanes,
                                    host_sensing_target_app_id=args.host_sensing_target_app_id,
                                    host_sensing_target_source=args.host_sensing_target_source,
                                    host_sensing_target_destination=args.host_sensing_target_destination,
                                    host_sensing_target_pg=args.host_sensing_target_pg,
                                    host_sensing_target_lane=args.host_sensing_target_lane,
                                    host_sensing_truth_node_a=host_sensing_truth_node_a,
                                    host_sensing_truth_node_b=host_sensing_truth_node_b,
                                    host_sensing_nominal_rate_bps=host_sensing_nominal_rate_bps,
                                    host_sensing_delivery_window_us=args.host_sensing_delivery_window_us,
                                    host_sensing_ewma_beta=args.host_sensing_ewma_beta,
                                    host_sensing_probe_bytes=args.host_sensing_probe_bytes,
                                    host_sensing_probe_period_us=args.host_sensing_probe_period_us,
                                    host_sensing_probe_timeout_us=args.host_sensing_probe_timeout_us,
                                    host_sensing_warmup_us=args.host_sensing_warmup_us,
                                    host_sensing_min_baseline_samples=args.host_sensing_min_baseline_samples,
                                    native_resource_log=args.native_resource_log,
                                    native_qp_mechanism_log=args.native_qp_mechanism_log,
                                    native_group_service_log=args.native_group_service_log,
                                    conweave_causal_trace=args.conweave_causal_trace,
                                    monitor_until_complete=args.monitor_until_complete,
                                    native_diag_log=args.native_diag_log,
                                    native_diag_interval_ns=args.native_diag_interval_ns,
                                    random_seed=args.seed)

    if args.cc == 'odin':
        config = config.replace('GLOBAL_T 1\n', 'GLOBAL_T 0\n')
        config += (f"ODIN_ETA {args.odin_eta}\nODIN_GAMMA {args.odin_gamma}\n"
                   f"ODIN_BETA_MBPS {args.odin_beta_mbps}\n"
                   f"ODIN_TBO_RATIO {args.odin_tbo_ratio}\nODIN_LOG {args.odin_log}\n"
                   f"ODIN_OUTPUT_FILE mix/output/{config_ID}/{config_ID}_out_odin.csv\n")
        for field, default in (('psi_floor', 0.0), ('path_align_alpha', 0.0), ('cc_scope', 'all')):
            value = getattr(args, 'odin_' + field)
            if value != default:
                config += f'ODIN_{field.upper()} {value}\n'
        if args.odin_path_align_alpha:
            config += f'ODIN_ALIGN_AUDIT_FILE mix/output/{config_ID}/{config_ID}_out_odin_align_audit.csv\n'
        if args.odin_resource_feedback:
            for key, value in [('FEEDBACK', 1), ('HOST', args.odin_resource_host),
                               ('PERIOD_NS', args.odin_resource_period_ns),
                               ('WINDOW_NS', args.odin_resource_window_ns),
                               ('DELAY_NS', args.odin_resource_delay_ns),
                               ('START_NS', args.odin_resource_start_ns)]:
                config += f'ODIN_RESOURCE_{key} {value}\n'
            if args.odin_resource_destinations:
                config += ('ODIN_RESOURCE_DESTINATIONS ' + str(len(args.odin_resource_destinations)) + ' ' +
                           ' '.join(map(str, args.odin_resource_destinations)) + '\n')
        if args.odin_int_share_mode:
            for key in ('share_mode', 'min_update_ns', 'window_ns', 'freshness_ns', 'probe_interval_ns'):
                config += f'ODIN_INT_{key.upper()} {getattr(args, "odin_int_" + key)}\n'
        if args.odin_update_on_inflight:
            config += 'ODIN_UPDATE_ON_INFLIGHT 1\n'
        if args.odin_int_audit:
            config += f'ODIN_INT_OUTPUT_FILE mix/output/{config_ID}/{config_ID}_out_odin_int.csv\n'
        if args.hrlb_enable:
            resource_log = int(bool(args.odin_resource_feedback)) * (
                args.odin_log if args.odin_resource_log is None else args.odin_resource_log)
            tuple_abs = os.path.abspath(args.hrlb_tuple_file)
            if not exists(tuple_abs):
                raise FileNotFoundError(tuple_abs)
            config += (
                f"ODIN_RESOURCE_LOG {resource_log}\n"
                f"HRLB_ENABLE 1\n"
                f"HRLB_POLICY {args.hrlb_policy}\n"
                f"HRLB_REDIRECT {args.hrlb_redirect}\n"
                f"HRLB_K {args.hrlb_k}\n"
                f"HRLB_CHUNK_BYTES {args.hrlb_chunk_bytes}\n"
                f"HRLB_DEPTH {args.hrlb_depth}\n"
                f"HRLB_THETA {args.hrlb_theta}\n"
                f"HRLB_FRESHNESS_NS {args.hrlb_freshness_ns}\n"
                f"HRLB_MAPPING_VERSION {args.hrlb_mapping_version}\n"
                f"HRLB_DECISION_LOG {args.hrlb_decision_log}\n"
                f"HRLB_TUPLE_FILE {tuple_abs}\n"
                f"HRLB_DECISION_OUTPUT_FILE mix/output/{config_ID}/{config_ID}_out_hrlb_decisions.csv\n"
                f"HRLB_MESSAGE_OUTPUT_FILE mix/output/{config_ID}/{config_ID}_out_hrlb_messages.csv\n"
            )
            config += f'HRLB_AUDIT_LOG {args.hrlb_audit_log}\nHRLB_MONITOR_FULL_WINDOW {args.hrlb_monitor_full_window}\n'
            if args.hrlb_gate_inflight0:
                config += f"HRLB_GATE_INFLIGHT0 {args.hrlb_gate_inflight0}\n"
            if args.hrlb_bg_resource_feedback:
                config += f"HRLB_BG_RESOURCE_FEEDBACK {args.hrlb_bg_resource_feedback}\n"
            if args.hrlb_lb_score_scope != 'auto':
                config += f"HRLB_LB_SCORE_SCOPE {args.hrlb_lb_score_scope}\n"
            for _, key, option, default in HRLB_PHASE2_OPTIONS:
                value = getattr(args, option)
                if value != default:
                    config += f'{key} {value}\n'
            if (args.hrlb_policy == 'seqbal_int' or args.hrlb_tail_int_guard) and args.hrlb_coord_delta_guard != 0.05:
                config += f"HRLB_COORD_DELTA_GUARD {args.hrlb_coord_delta_guard}\n"
            if args.hrlb_policy == 'coord':
                config += (
                    f"HRLB_COORD_DELTA_PSI {args.hrlb_coord_delta_psi}\n"
                    f"HRLB_COORD_EPS_T {args.hrlb_coord_eps_t}\n"
                    f"HRLB_COORD_DELTA_GUARD {args.hrlb_coord_delta_guard}\n"
                    f"HRLB_COORD_TAIL_MODE {args.hrlb_coord_tail_mode}\n"
                    f"HRLB_COORD_TAIL_CHUNKS {args.hrlb_coord_tail_chunks}\n"
                    f"HRLB_COORD_TAIL_BREAK {args.hrlb_coord_tail_break}\n"
                    f"HRLB_COORD_HEALTHY_GUARD {args.hrlb_coord_healthy_guard}\n"
                    f"HRLB_DECISION_DEDUP {args.hrlb_decision_dedup}\n"
                )

    if args.cc in ('powertcp', 'powertcp_delay'):
        default_gamma = 0.9 if args.cc == 'powertcp' else 0.7
        effective_gamma = default_gamma if args.powertcp_gamma < 0 else args.powertcp_gamma
        config += f"POWERTCP_GAMMA {effective_gamma}\nPOWERTCP_AI {args.powertcp_ai_mbps}Mb/s\n"

    if args.u_target is not None:
        config = config.replace('U_TARGET 0.95\n', f'U_TARGET {args.u_target}\n')
    if args.global_t is not None:
        config = config.replace('GLOBAL_T 1\n', f'GLOBAL_T {args.global_t}\n').replace(
            'GLOBAL_T 0\n', f'GLOBAL_T {args.global_t}\n')

    config = config.replace('PACKET_PAYLOAD_SIZE 1000\n',
                            f'PACKET_PAYLOAD_SIZE {args.packet_payload_bytes}\n')
    if args.min_rate_mbps != 100:
        config = config.replace('MIN_RATE 100Mb/s\n', f'MIN_RATE {args.min_rate_mbps}Mb/s\n')
    for key, value, default in [('ONE_HOP_DELAY_NS', args.link_delay_ns, 1000),
                                ('EXPECTED_BDP_BYTES', args.expected_bdp_bytes, 0),
                                ('BUFFER_SIZE_BYTES', args.buffer_bytes, 0)]:
        if value != default:
            config += f'{key} {value}\n'
    if args.odin_log_flow_ids:
        config += ('ODIN_LOG_FLOW_IDS ' + str(len(args.odin_log_flow_ids)) + ' ' +
                   ' '.join(map(str, args.odin_log_flow_ids)) + '\n')
    with open(config_name, "w") as file:
        file.write(config)

    manifest_path = os.path.join(output_dir, "run_manifest.json")
    manifest = {
        "schema_version": 2,
        "run_id": config_ID,
        "status": "prepared",
        "created_at": datetime.now().astimezone().isoformat(),
        "git": git_metadata(),
        "parent_git": git_metadata(str(Path(__file__).resolve().parents[2])),
        "job_trace": job_metadata,
        "command": sys.argv,
        "binary": runtime_binary_metadata(SIM_BINARY) if exists(SIM_BINARY) else {
            "absolute_path": os.path.abspath(SIM_BINARY), "sha256": None,
            "runtime_sha256": None, "runtime_artifacts": [],
        },
        "trace": trace_metadata,
        "config": {
            "sha256": sha256_file(config_name),
            "topology": topo,
            "cc": args.cc,
            "lb": args.lb,
            "pfc": enabled_pfc,
            "irn": enabled_irn,
            "load": netload,
            "seed": args.seed,
            "simul_time_s": float(args.simul_time),
            "v5_nsub": args.v5_nsub,
            "v5_chunk_bytes": args.v5_chunk_bytes,
            "v5_size_gate_bytes": args.v5_size_gate_bytes,
            "v5_oracle_policy": args.v5_oracle_policy,
            "v5_policy": v5_policy,
            "v5_oracle_bad_spine": args.v5_oracle_bad_spine,
            "v5_chunk_commit_rate_gbps": args.v5_chunk_commit_rate_gbps,
            "v5_chunk_log": args.v5_chunk_log,
            "v5_qp_pool": args.v5_qp_pool,
            "v5_qp_pool_size": args.v5_qp_pool_size,
            "v5_wqe_log": args.v5_wqe_log,
            "v5_qp_state_log": args.v5_qp_state_log,
            "v5_estimator_enable": args.v5_estimator_enable,
            "v5_estimator_log": args.v5_estimator_log,
            "sflowlet_est_time_us": args.sflowlet_est_time_us,
            "sflowlet_ewma_beta": args.sflowlet_ewma_beta,
            "sflowlet_persist_windows": args.sflowlet_persist_windows,
            "sflowlet_degrade_ratio": args.sflowlet_degrade_ratio,
            "sflowlet_backlog_thresh_bytes": args.sflowlet_backlog_thresh_bytes,
            "v5_estimator_stale_periods": args.v5_estimator_stale_periods,
            "v5_probe_period_us": args.v5_probe_period_us,
            "v5_probe_bytes": args.v5_probe_bytes,
            "v5_binary_hold_us": args.v5_binary_hold_us,
            "v5_seqbalance_phi_us": args.v5_seqbalance_phi_us,
            "host_sensing_enable": args.host_sensing_enable,
            "host_sensing_app_lanes": [
                {"app_id": app_id, "lane": lane} for app_id, lane in app_lane_pairs
            ],
            "host_sensing_target_app_id": args.host_sensing_target_app_id,
            "host_sensing_target_source": args.host_sensing_target_source,
            "host_sensing_target_destination": args.host_sensing_target_destination,
            "host_sensing_target_pg": args.host_sensing_target_pg,
            "host_sensing_target_lane": args.host_sensing_target_lane,
            "host_sensing_truth_link": [
                host_sensing_truth_node_a, host_sensing_truth_node_b
            ],
            "host_sensing_nominal_rate_bps": host_sensing_nominal_rate_bps,
            "host_sensing_delivery_window_us": args.host_sensing_delivery_window_us,
            "host_sensing_ewma_beta": args.host_sensing_ewma_beta,
            "host_sensing_probe_bytes": args.host_sensing_probe_bytes,
            "host_sensing_probe_period_us": args.host_sensing_probe_period_us,
            "host_sensing_probe_timeout_us": args.host_sensing_probe_timeout_us,
            "host_sensing_warmup_us": args.host_sensing_warmup_us,
            "host_sensing_min_baseline_samples": args.host_sensing_min_baseline_samples,
            "native_resource_log": args.native_resource_log,
            "native_qp_mechanism_log": args.native_qp_mechanism_log,
            "native_group_service_log": args.native_group_service_log,
            "conweave_causal_trace": args.conweave_causal_trace,
            "monitor_until_complete": args.monitor_until_complete,
            "sw_monitoring_interval_ns": args.sw_monitoring_interval,
            "native_diag_log": args.native_diag_log,
            "native_diag_interval_ns": args.native_diag_interval_ns,
            "degrade_direction": args.degrade_direction,
            "degrade_mode": args.degrade_mode,
            "degrade_start_us": args.degrade_start_us,
            "flap_period_us": args.flap_period_us,
            "flap_frac_hi": args.flap_frac_hi,
            "link_degrade": link_degrade,
            "link_degrade_events": [
                {"time_us": t, "node_a": a, "node_b": b, "fraction": f}
                for (t, a, b, f) in events
            ] if args.degrade_link else [],
        },
    }
    if args.cc == 'odin':
        manifest['config']['odin'] = dict(
            implementation='odin-paper-ns3-v1', eta=args.odin_eta, gamma=args.odin_gamma,
            beta_mbps=args.odin_beta_mbps, tbo_ratio=args.odin_tbo_ratio, log=args.odin_log,
            psi_floor=args.odin_psi_floor, path_align_alpha=args.odin_path_align_alpha,
            cc_scope=args.odin_cc_scope, update_on_inflight=args.odin_update_on_inflight,
            initial_u=1, initial_rate='nic_line_rate', active_until='final_ack',
            sample='current_queue_max_hop_no_extra_ewma', global_t=0)
        if args.odin_resource_feedback:
            manifest['config']['odin']['resource_feedback'] = dict(
                channel='ideal_scheduled_event_zero_wire_overhead', host=args.odin_resource_host,
                destinations=args.odin_resource_destinations, period_ns=args.odin_resource_period_ns,
                window_ns=args.odin_resource_window_ns, delay_ns=args.odin_resource_delay_ns,
                start_ns=args.odin_resource_start_ns, ack_cc_after_start=False,
                qp_order='ascending_message_id_lane' if args.hrlb_enable else 'ascending_flow_id',
                zero_psi='skip', unsent_only=True)
        if args.odin_int_share_mode or args.odin_int_audit:
            manifest['config']['odin']['real_int'] = dict(
                share_mode=args.odin_int_share_mode, int_mode=2 if args.odin_int_share_mode else 0,
                gate_inflight0=bool(args.odin_int_share_mode and args.hrlb_gate_inflight0),
                min_update_ns=args.odin_int_min_update_ns, window_ns=args.odin_int_window_ns,
                freshness_ns=args.odin_int_freshness_ns, probe_interval_ns=args.odin_int_probe_interval_ns,
                audit=args.odin_int_audit)
            if args.odin_int_share_mode and args.hrlb_gate_inflight0 == 2:
                manifest['config']['odin']['real_int']['gate_inflight0_mode'] = 2
        if args.hrlb_enable:
            manifest['config']['hrlb'] = dict(
                policy=args.hrlb_policy, redirect=args.hrlb_redirect, k=args.hrlb_k,
                lb_score_scope=(args.hrlb_lb_score_scope if args.hrlb_lb_score_scope != 'auto' else
                                'divergent' if args.hrlb_policy == 'coord' and args.hrlb_redirect else 'full'),
                chunk_bytes=args.hrlb_chunk_bytes, depth=args.hrlb_depth, theta=args.hrlb_theta,
                freshness_ns=args.hrlb_freshness_ns, mapping_version=args.hrlb_mapping_version,
                decision_log=args.hrlb_decision_log,
                gate_inflight0=args.hrlb_gate_inflight0,
                bg_resource_feedback=args.hrlb_bg_resource_feedback,
                coord_delta_psi=args.hrlb_coord_delta_psi,
                coord_eps_t=args.hrlb_coord_eps_t,
                coord_delta_guard=args.hrlb_coord_delta_guard,
                coord_tail_mode=args.hrlb_coord_tail_mode,
                coord_tail_chunks=args.hrlb_coord_tail_chunks,
                coord_tail_break=args.hrlb_coord_tail_break,
                coord_healthy_guard=args.hrlb_coord_healthy_guard,
                decision_dedup=args.hrlb_decision_dedup,
                audit_log=args.hrlb_audit_log,
                monitor_full_window=args.hrlb_monitor_full_window,
                odin_resource_log=resource_log,
                feedback='periodic' if args.odin_resource_feedback else 'ack',
                tuple_file=os.path.abspath(args.hrlb_tuple_file),
                tuple_sha256=sha256_file(os.path.abspath(args.hrlb_tuple_file)))
            manifest['config']['hrlb'].update(
                {field: getattr(args, option) for field, _, option, _ in HRLB_PHASE2_OPTIONS})
    manifest['config']['physical'] = dict(
        packet_payload_bytes=args.packet_payload_bytes, link_delay_ns=args.link_delay_ns,
        expected_bdp_bytes=bdp, buffer_bytes=args.buffer_bytes or int(float(buffer) * 1024 * 1024),
        min_rate_mbps=args.min_rate_mbps, odin_log_flow_ids=args.odin_log_flow_ids)
    if args.trace_seed is not None:
        manifest.update(trace_seed=args.trace_seed, simulator_seed=args.seed)
    write_json(manifest_path, manifest)
    if args.prepare_only:
        print('Prepared configuration only: ' + config_name)
        return

    # run program
    print("Running simulation...")
    output_log = config_name.replace(".txt", ".log")
    if not exists(SIM_BINARY):
        raise FileNotFoundError(
            "{} does not exist. Run './waf build' once before starting simulations.".format(SIM_BINARY))
    sim_binary = os.path.abspath(SIM_BINARY)
    sim_env, lib_path_var, lib_dir = direct_run_env()
    run_prefix = "{lib_path_var}={lib_dir}:${lib_path_var}".format(
        lib_path_var=lib_path_var, lib_dir=lib_dir)
    run_command = "{run_prefix} {sim_binary} {config_name} > {output_log} 2>&1".format(
        run_prefix=run_prefix, sim_binary=sim_binary, config_name=config_name, output_log=output_log)
    with open(history_path, "a") as history:
        history.write(run_command + "\n")
        history.write(
            "{run_prefix} gdb --args {sim_binary} {config_name}\n".format(
                run_prefix=run_prefix, sim_binary=sim_binary, config_name=config_name)
        )
        history.write("\n")

    print(run_command)
    with open(output_log, "w") as log_file:
        subprocess.check_call([sim_binary, config_name],
                              stdout=log_file, stderr=subprocess.STDOUT,
                              env=sim_env)

    fct_output = os.path.join(output_dir, "{}_out_fct.txt".format(config_ID))
    manifest["status"] = "simulation_complete"
    manifest["completed_at"] = datetime.now().astimezone().isoformat()
    manifest["completion"] = parse_completion_counts(output_log, fct_output)
    manifest["completion"]["job_membership_available"] = job_metadata is not None
    write_json(manifest_path, manifest)

    ####################################################
    #                 Analyze the output FCT           #
    ####################################################
    # NOTE: collect data except warm-up and cold-finish period
    fct_analysis_time_limit_begin = int(
        flowgen_start_time * 1e9) + int(0.005 * 1e9)  # warmup
    fct_analysistime_limit_end = int(
        flowgen_stop_time * 1e9) + int(0.05 * 1e9)  # extra term

    print("Analyzing output FCT...")
    fct_command = [
        sys.executable, "fctAnalysis.py", "-id", config_ID, "-dir", os.getcwd(),
        "-bdp", str(bdp), "-sT", str(fct_analysis_time_limit_begin),
        "-fT", str(fct_analysistime_limit_end),
    ]
    print(" ".join(fct_command) + " > /dev/null 2>&1")
    subprocess.run(fct_command, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                   check=False)

    if lb_mode == 9: # ConWeave Logging
        ################################################################
        #             Analyze hardware resource of ConWeave            #
        ################################################################
        # NOTE: collect data except warm-up and cold-finish period
        queue_analysis_time_limit_begin = int(
            flowgen_start_time * 1e9) + int(0.005 * 1e9)  # warmup
        queue_analysistime_limit_end = int(flowgen_stop_time * 1e9)
        print("Analyzing output Queue...")
        queue_command = [
            sys.executable, "queueAnalysis.py", "-id", config_ID, "-dir", os.getcwd(),
            "-sT", str(queue_analysis_time_limit_begin),
            "-fT", str(queue_analysistime_limit_end),
        ]
        print(" ".join(queue_command) + " > /dev/null 2>&1")
        subprocess.run(queue_command, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                       check=False)

    print("\n\n============== Done ============== ")


if __name__ == "__main__":
    main()
