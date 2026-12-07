#ifndef NETWORK_LOAD_BALANCE_EXPERIMENT_CONFIG_H
#define NETWORK_LOAD_BALANCE_EXPERIMENT_CONFIG_H

#include <ns3/core-module.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace nlb {

// Round once at the input boundary; Seconds(double) can truncate by one tick.
inline uint64_t RoundedSecondsToNs(double seconds) {
    return static_cast<uint64_t>(std::llround(seconds * 1000000000.0));
}

namespace LbMode {
constexpr uint32_t kEcmp = 0;
constexpr uint32_t kDrill = 2;
constexpr uint32_t kConga = 3;
constexpr uint32_t kLetflow = 6;
constexpr uint32_t kConweave = 9;
constexpr uint32_t kSflowlet = 11;
}  // namespace LbMode

struct LoadBalancerConfig {
    uint32_t mode = LbMode::kEcmp;

    ns3::Time conga_flowlet_timeout = ns3::MicroSeconds(100);
    ns3::Time conga_dre_time = ns3::MicroSeconds(50);
    ns3::Time conga_aging_time = ns3::MicroSeconds(500);
    uint32_t conga_quantize_bit = 3;
    double conga_alpha = 0.2;

    ns3::Time letflow_flowlet_timeout = ns3::MicroSeconds(100);
    ns3::Time letflow_aging_time = ns3::MilliSeconds(2);

    ns3::Time conweave_extra_reply_deadline = ns3::MicroSeconds(4);
    ns3::Time conweave_path_pause_time = ns3::MicroSeconds(8);
    ns3::Time conweave_tx_expiry_time = ns3::MicroSeconds(1000);
    ns3::Time conweave_extra_voq_flush_time = ns3::MicroSeconds(32);
    ns3::Time conweave_default_voq_waiting_time = ns3::MicroSeconds(500);
    bool conweave_path_aware_rerouting = true;

    ns3::Time sflowlet_est_time = ns3::MicroSeconds(200);
    double sflowlet_ewma_beta = 1.0 / 64.0;
    uint32_t sflowlet_persist_windows = 3;
    double sflowlet_degrade_ratio = 0.85;
    uint64_t sflowlet_backlog_thresh_bytes = 0;
    uint32_t sflowlet_weight_mode = 1;
    ns3::Time sflowlet_flowlet_timeout = ns3::MicroSeconds(100);
    uint32_t sflowlet_switch_log = 0;
    uint32_t sflowlet_ooo_log = 0;
};

struct TrafficConfig {
    uint32_t v5_nsub = 1;
    uint32_t v5_chunk_bytes = 0;
    uint32_t v5_size_gate_bytes = 104000;
    std::string v5_oracle_policy = "uniform";
    // Empty means an old config: derive behavior from v5_oracle_policy.
    std::string v5_policy;
    uint32_t v5_oracle_bad_spine = 0;
    double v5_chunk_commit_rate_gbps = 100.0;
    uint32_t v5_chunk_log = 0;
    uint32_t v5_qp_pool = 0;
    uint32_t v5_qp_pool_size = 4;
    uint32_t v5_wqe_log = 0;
    uint32_t v5_qp_state_log = 0;
    uint32_t v5_estimator_enable = 0;
    uint32_t v5_estimator_log = 0;
    uint32_t v5_estimator_stale_periods = 5;
    uint64_t v5_probe_period_us = 0;
    uint32_t v5_probe_bytes = 0;
    uint64_t v5_binary_hold_us = 0;
    uint64_t v5_seqbalance_phi_us = 32;
};

struct HostSensingConfig {
    uint32_t enable = 0;
    std::unordered_map<uint32_t, uint32_t> app_lanes;
    uint32_t target_app_id = 0;
    uint32_t target_source = 0;
    uint32_t target_destination = 8;
    uint32_t target_pg = 3;
    uint32_t target_lane = 0;
    uint32_t truth_node_a = 16;
    uint32_t truth_node_b = 18;
    uint64_t nominal_rate_bps = 100000000000lu;
    uint64_t delivery_window_us = 200;
    double ewma_beta = 0.25;
    uint32_t probe_bytes = 4096;
    uint64_t probe_period_us = 200;
    uint64_t probe_timeout_us = 1000;
    uint64_t warmup_us = 5000;
    uint32_t min_baseline_samples = 20;
};

struct HrlbConfig {
    uint32_t enable = 0;
    std::string policy = "uniform";
    uint32_t redirect = 0;
    uint32_t k = 4;
    uint32_t chunk_bytes = 64000;
    uint32_t depth = 2;
    double theta = 1.0;
    uint64_t freshness_ns = 16000;
    uint32_t mapping_version = 1;
    uint32_t decision_log = 0;
    uint32_t odin_resource_log = 1;
    uint32_t gate_inflight0 = 0;
    uint32_t bg_resource_feedback = 0;
    uint32_t dyn_depth_enable = 0;
    uint32_t cold_start_d1 = 1;
    uint32_t tail_drain_enable = 0;
    uint32_t tail_int_guard = 0;
    double dyn_depth_ratio = 1.5;
    double tail_drain_eps = 0.15;
    double svc_ewma_alpha = 0.3;
    std::string dyn_depth_mode = "rel";
    double dyn_depth_rtt_mult = 20.0;
    double cross_dst_ratio = 1.2;
    std::string svc_obs_mode = "svc";
    std::string tail_fast_estimator = "ewma";
    bool UsesCrossDepth() const {
        return dyn_depth_mode == "rel_self" || dyn_depth_mode == "rel_peer_avail" ||
               dyn_depth_mode == "rel_cross";
    }
    bool UsesPhase2() const {
        return policy == "seqbal_int" || dyn_depth_enable || tail_drain_enable ||
               (policy == "wc" && depth == 1);
    }
    bool ValidPhase2(uint32_t int_mode, bool periodic) const;

    double coord_delta_psi = 0.10;
    double coord_eps_t = 0.25;
    double coord_delta_guard = 0.05;
    // Defaults preserve frozen v1/v2 behavior; v3 opts in explicitly.
    std::string lb_score_scope = "auto";
    std::string coord_tail_mode = "all";
    uint32_t coord_tail_chunks = 8;
    uint32_t coord_tail_break = 0;
    uint32_t coord_healthy_guard = 0;
    uint32_t decision_dedup = 0;
    uint32_t audit_log = 0;
    uint32_t monitor_full_window = 0;
};

struct CongestionControlConfig {
    uint32_t mode = 1;
    double odin_psi_floor = 0.0, odin_path_align_alpha = 0.0;
    std::string odin_cc_scope = "all";
    double odin_eta = 0.95, odin_gamma = 0.1, odin_beta_mbps = 5;
    double odin_tbo_ratio = 1.0 / 16;
    uint32_t odin_resource_feedback = 0, odin_resource_host = 0;
    uint32_t odin_int_share_mode = 0;
    uint32_t odin_update_on_inflight = 0;
    uint64_t odin_int_min_update_ns = 8000, odin_int_window_ns = 8000;
    uint64_t odin_int_freshness_ns = 16000, odin_int_probe_interval_ns = 16000;
    uint64_t odin_resource_period_ns = 8000, odin_resource_window_ns = 32000;
    uint64_t odin_resource_delay_ns = 2000, odin_resource_start_ns = 0;
    std::set<uint32_t> odin_resource_destinations;
    bool enable_qcn = true;
    bool enable_pfc = true;
    bool use_dynamic_pfc_threshold = true;
    double pause_time = 5;

    double alpha_resume_interval = 55;
    double rp_timer = 300;
    double ewma_gain = 0.0;
    double rate_decrease_interval = 4;
    uint32_t fast_recovery_times = 1;
    std::string rate_ai;
    std::string rate_hai;
    std::string min_rate = "100Mb/s";
    std::string dctcp_rate_ai = "1000Mb/s";
    double powertcp_gamma = -1.0;
    std::string powertcp_ai = "150Mb/s";

    bool clamp_target_rate = false;
    bool l2_back_to_zero = false;
    uint32_t l2_chunk_size = 0;
    uint32_t l2_ack_interval = 0;
    uint32_t has_win = 1;
    uint32_t global_t = 1;
    uint32_t mi_thresh = 5;
    bool var_win = false;
    bool fast_react = true;
    bool multi_rate = true;
    bool sample_feedback = false;
    double u_target = 0.95;
    uint32_t int_multi = 1;
    bool rate_bound = true;
    int enable_irn = 0;

    std::unordered_map<uint64_t, uint32_t> rate_to_kmax;
    std::unordered_map<uint64_t, uint32_t> rate_to_kmin;
    std::unordered_map<uint64_t, double> rate_to_pmax;
};

struct MonitoringConfig {
    uint64_t qlen_start = 0;
    uint64_t qlen_end = 0;
    uint32_t switch_interval_ns = 10000;
    uint64_t cnp_start_ns = 0;
    uint64_t cnp_bucket_ns = 100000;
    uint64_t irn_start_ns = 0;
    uint64_t irn_bucket_ns = 100000;
    uint32_t odin_log = 0;
    std::set<int32_t> odin_log_flow_ids;
    uint32_t native_resource_log = 0;
    uint32_t native_qp_mechanism_log = 0;
    uint32_t native_group_service_log = 0;
    uint32_t conweave_causal_trace = 0;
    uint32_t monitor_until_complete = 0;
    uint32_t native_diag_log = 0;
    uint64_t native_diag_interval_ns = 10000;
};

struct IoConfig {
    std::string topology_file;
    std::string flow_file;
    std::string flow_input_file = "flow.txt";
    std::string odin_output_file = "odin.csv";
    std::string odin_int_output_file, odin_align_audit_file;
    std::string fct_output_file = "fct.txt";
    std::string pfc_output_file = "pfc.txt";
    std::string cnp_output_file = "cnp.txt";
    std::string qlen_mon_file = "qlen.txt";
    std::string voq_mon_file = "voq.txt";
    std::string voq_mon_detail_file = "voq_detail.txt";
    std::string uplink_mon_file = "uplink.txt";
    std::string conn_mon_file = "conn.txt";
    std::string path_delay_mon_file = "path_delay.txt";
    std::string est_error_output_file = "est_error.txt";
    std::string flowlet_switch_output_file = "flowlet_switch.txt";
    std::string ooo_event_output_file = "ooo_events.txt";
    std::string v5_chunk_output_file = "v5_chunk.txt";
    std::string v5_wqe_output_file = "v5_wqe.txt";
    std::string v5_qp_state_output_file = "v5_qp_state.txt";
    std::string v5_estimator_output_file = "v5_estimator.csv";
    std::string native_path_counter_output_file = "native_path_counter.csv";
    std::string native_event_output_file = "native_events.csv";
    std::string native_resource_output_file = "native_resources.csv";
    std::string native_qp_output_file = "native_qp.csv";
    std::string native_pfc_output_file = "native_pfc.csv";
    std::string native_path_map_output_file = "native_path_map.csv";
    std::string conweave_causal_trace_output_file = "conweave_causal_trace.csv";
    std::string host_sensing_output_file = "host_sensing.csv";
    std::string host_probe_output_file = "host_probe.csv";
    std::string host_path_truth_output_file = "host_path_truth.csv";
    std::string host_probe_truth_output_file = "host_probe_truth.csv";
    std::string hrlb_tuple_file;
    std::string hrlb_decision_output_file = "hrlb_decisions.csv";
    std::string hrlb_message_output_file = "hrlb_messages.csv";
};

struct LinkDegradeEvent {
    uint64_t time_us;
    uint32_t node_a;
    uint32_t node_b;
    double fraction;
};

struct FailureConfig {
    uint64_t link_down_time_us = 0;
    uint32_t link_down_a = 0;
    uint32_t link_down_b = 0;
    bool link_degrade_bidirectional = true;
    std::vector<LinkDegradeEvent> link_degrade_events;
};

struct ExperimentConfig {
    LoadBalancerConfig lb;
    TrafficConfig traffic;
    CongestionControlConfig cc;
    MonitoringConfig monitoring;
    HostSensingConfig host_sensing;
    HrlbConfig hrlb;
    IoConfig io;
    FailureConfig failures;

    uint64_t expected_bdp_bytes = 0;
    uint64_t one_hop_delay_ns = 1000;
    std::string data_rate;
    std::string link_delay;
    uint32_t packet_payload_size = 1000;
    double flowgen_start_time = 2.0;
    double flowgen_stop_time = 2.5;
    // Share an integer-nanosecond epoch across monitoring and resource feedback.
    // Seconds(double) can truncate a nominal nanosecond boundary by one tick.
    uint64_t FlowgenStartNs() const {
        return RoundedSecondsToNs(flowgen_start_time);
    }
    double simulator_extra_time = 0.1;
    double error_rate_per_link = 0.0;
    uint32_t buffer_size_mb = 0;
    uint32_t buffer_size_bytes = 0;
    double load = 10.0;
    int random_seed = 1;
};

bool LoadExperimentConfig(const std::string& path, ExperimentConfig* config);

}  // namespace nlb

#endif  // NETWORK_LOAD_BALANCE_EXPERIMENT_CONFIG_H
