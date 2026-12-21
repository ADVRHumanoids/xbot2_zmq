#include <xbot2/rt_plugin/control_plugin.h>
#include <xbot2/system/thread.h>
#include <yaml-cpp/yaml.h>
#include <zmq.hpp>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <cmath>

#include "zmq_io_trajectory.h"

typedef double DoubleType;
typedef int IntType;

static_assert(sizeof(DoubleType) == 8, "DoubleType is not 64 bits");
static_assert(sizeof(IntType) == 4, "IntType is not 32 bits");

namespace XBot {

/**
 * Anomaly report returned by ClientDelayStats::update()
 */
struct DelayStatus {
    int missed_packets = 0;             // >0  -> packets lost since the previous command
    bool abnormal_delay = false;        // transport delay > 5 sigma over the running mean
    bool abnormal_inter_packet = false; // gap between packets > 5 sigma (client rate jitter)
    int packets_since_last = 0;
    double delay_ms = 0.0, avg_delay_ms = 0.0, jitter_ms = 0.0;
    double ipt_ms = 0.0, avg_ipt_ms = 0.0, ipt_jitter_ms = 0.0;
};

struct ClientDelayStats {
    static constexpr size_t WINDOW = 100;
    std::array<int64_t, WINDOW> delays_ns{};
    std::array<int64_t, WINDOW> inter_packet_ns{};
    size_t head = 0;
    size_t count = 0;
    int64_t sum = 0;
    int64_t ipt_sum = 0;
    double avg_delay_ns = 0.0;
    double jitter_ns = 0.0;
    double avg_inter_packet_ns = 0.0;
    double inter_packet_jitter_ns = 0.0;
    uint32_t last_seq = 0;
    uint64_t last_update_ns = 0;

    /**
     * Updates the running windows and RETURNS the anomalies detected.
     */
    DelayStatus update(int64_t delay_ns, uint32_t seq);

    void reset(uint32_t initial_seq);
};

class ZmqIO : public ControlPlugin {

public:

    using ControlPlugin::ControlPlugin;

    bool on_initialize() override;
    void run() override;
    void on_stop() override;
    void on_abort() override;
    void on_close() override;

    ~ZmqIO();

private:

    using Blobs = std::vector<zmq::message_t>;

    void publish_state();
    void recv_cmd_v3();
    double state_stamp_now() const;

    // Request/reply service. Runs on _service_thread, which is the only user of
    // req_resp_socket and of getPluginState() (xbot2 service clients must be
    // called from the thread that created them).
    void service_loop();
    void stop_service_thread();
    std::string handle_request(const Blobs& frames, Journal& j, Blobs& out_blobs);

    // One handler per request type. Each fills resp["success"], resp["message"]
    // and, when it has any, resp["data"].
    void srv_urdf(const YAML::Node& req, YAML::Node& resp);
    void srv_srdf(const YAML::Node& req, YAML::Node& resp);
    void srv_joint_names(const YAML::Node& req, YAML::Node& resp);
    void srv_imu_names(const YAML::Node& req, YAML::Node& resp);
    void srv_set_filter_frequency_hz(const YAML::Node& req, YAML::Node& resp);
    void srv_plugin_status(const YAML::Node& req, YAML::Node& resp);
    void srv_plugin_command(const YAML::Node& req, YAML::Node& resp);
    void srv_safety_restore(const YAML::Node& req, YAML::Node& resp);
    void srv_status(const YAML::Node& req, YAML::Node& resp);

    // Trajectory requests (zmq_io_trajectory.cpp). in_blobs are the request frames after
    // the yaml header; out_blobs are sent after the yaml reply.
    void srv_traj_submit(const YAML::Node& req, const Blobs& in_blobs, YAML::Node& resp, Blobs& out_blobs);
    void srv_traj_status(const YAML::Node& req, const Blobs& in_blobs, YAML::Node& resp, Blobs& out_blobs);
    void srv_traj_fetch(const YAML::Node& req, const Blobs& in_blobs, YAML::Node& resp, Blobs& out_blobs);
    void srv_traj_cancel(const YAML::Node& req, const Blobs& in_blobs, YAML::Node& resp, Blobs& out_blobs);

    // --- trajectory executor, service-thread side ---
    enum class TrajCmd { None, Submit, Cancel };
    struct TrajInbox {
        TrajCmd cmd = TrajCmd::None;
        bool done = false;              // set by the loop once processed
        TrajPtr traj;                   // Submit: the trajectory; back to the service thread if refused
        TrajPolicy policy = TrajPolicy::Reject;
        uint64_t cancel_id = 0;         // Cancel
        bool cancel_all = false;
        bool accepted = false;          // Submit verdict
        TrajEnd verdict;                // Submit refusal reason
        int cancelled = 0;              // Cancel: number of trajectories cancelled
    };
    struct TrajSnapshot {
        uint64_t running_id = 0;
        double running_elapsed = 0.0;
        double running_duration = 0.0;
        int running_ticks = 0;
        std::vector<uint64_t> queue;    // ids, in execution order
    };
    bool traj_init();
    bool traj_send_to_loop(TrajInbox& in);
    void traj_collect();
    void traj_evict_oldest_result();
    std::string traj_reason_text(const TrajEnd& e, const std::vector<std::string>& joint_names) const;

    // --- trajectory executor, loop side ---
    bool traj_tick();
    void traj_read_state(uint32_t groups);
    void traj_sync();
    void traj_accept(TrajInbox& in);
    void traj_cancel(TrajInbox& in);
    bool traj_check_start(Trajectory& t, TrajEnd& why);
    bool traj_start(TrajPtr& t, TrajEnd& why);
    void traj_start_next();
    void traj_step();
    void traj_hold(Trajectory& t);
    void traj_finish(TrajPtr t, TrajState state, TrajEnd end = TrajEnd());
    void traj_end_all(TrajReason reason);
    void traj_flush_ended_blocking();
    void drain_incoming_commands();

    void getJointPosition(Eigen::Ref<Eigen::VectorXd> out) const;
    void getMotorPosition(Eigen::Ref<Eigen::VectorXd> out) const;
    void getJointPositionReference(Eigen::Ref<Eigen::VectorXd> out) const;
    int getStateJointNum() const;
    std::vector<std::string> getStateJointNames() const;
    void readToMat(const std::string& data_str, Eigen::Ref<Eigen::MatrixXd> out,
                      int rows, int cols);
    void readToMat(const std::string& data_str, Eigen::Ref<Eigen::MatrixXi> out,
                      int rows, int cols);
    void readToMat(const DoubleType* data, size_t byte_size, Eigen::Ref<Eigen::MatrixXd> out,
                      int rows, int cols);
    void readToMat(const IntType* data, size_t byte_size, Eigen::Ref<Eigen::MatrixXi> out,
                      int rows, int cols);
    std::vector<uint8_t> build_state_msg_raw(std::vector<std::string> imu_names,
                                    Eigen::Ref<Eigen::MatrixXd> joints_state,
                                    int joints_num,
                                    Eigen::Ref<Eigen::MatrixXd> imus_state);
    std::unique_ptr<zmq::context_t> context;
    std::unique_ptr<zmq::socket_t> cmd_subscriber, req_resp_socket, raw_publisher;
    std::shared_ptr<std::atomic_bool> _safety_flag;

    uint32_t seq = 0;
    JointNameMap jmap;

    chrono::steady_clock::time_point cmd_timeout;
    long cmd_consecutive_steps = 0;

    std::map<uint64_t, ClientDelayStats> _client_delay_stats;

    // Written by run(), read by the service thread ('status' request).
    std::atomic<uint64_t> _last_state_publish_ns{0};

    // Clock of the state stamps: system (default) or steady.
    bool _stamp_on_steady_clock = false;

    // Served by the request/reply service; set in on_initialize, read-only afterwards.
    std::string _urdf, _srdf;
    std::vector<std::string> _joint_names, _imu_names;

    std::unique_ptr<XBot::thread> _service_thread;
    std::atomic_bool _service_run{false};

    // --- trajectory executor ---

    // Parameters (set in on_initialize, read-only afterwards)
    int _traj_max_samples = 60000;           // longest trajectory, in control ticks
    int _traj_max_queue = 8;                 // queued trajectories (excluding the running one)
    double _traj_max_recording_mb = 256.0;   // recordings + waypoints of queued/running/unfetched trajectories
    double _traj_start_tolerance = 0.05;     // default max |first waypoint - reference position| [rad]
    bool _traj_clamp_to_limits = false;      // clamp position commands to the joint limits
    double _traj_vel_limit = 0.0;            // |joint velocity| abort threshold, 0 = disabled
    double _traj_eff_limit = 0.0;            // |joint effort| abort threshold, 0 = disabled
    double _traj_pos_err_limit = 0.0;        // |position - filtered position reference| abort threshold, 0 = disabled

    // Robot constants (set in on_initialize, read-only afterwards)
    double _period_s = 0.001;
    int _nv = 0;
    int _nv_offset = 0;                      // index of the first state joint in nv-sized vectors
    Eigen::VectorXd _qmin_all, _qmax_all;    // nv-sized joint limits

    // Shared between the service thread and the loop, under _traj_mtx. The loop only try_locks it.
    std::mutex _traj_mtx;
    std::condition_variable _traj_cv;
    TrajInbox _traj_inbox;
    std::atomic_bool _traj_inbox_pending{false};
    std::vector<TrajPtr> _traj_outbox;       // ended trajectories, loop -> service thread
    TrajSnapshot _traj_snapshot;

    // Owned by the loop
    TrajPtr _traj_running;
    std::vector<TrajPtr> _traj_queue;        // capacity _traj_max_queue
    std::vector<TrajPtr> _traj_ended;        // ended, not yet moved to the outbox
    bool _traj_snapshot_stale = false;
    uint64_t _traj_warn_last_ns = 0;
    Eigen::VectorXd _ts_q, _ts_q_min, _ts_posref, _ts_posref_min, _ts_cmdref, _ts_cmdref_min, _ts_stiff,
                    _ts_motor_q, _ts_motor_q_min, _ts_motor_tau, _ts_temp_motor, _ts_temp_board;
    // nv-sized: 1 for the joints zmq_io commands (streamed commands or trajectories), until the
    // resources are released. For them the start check uses the position reference zmq_io set
    // (_ts_cmdref_min) instead of the reported one (see traj_check_start).
    std::vector<char> _ts_commanded;

    // Owned by the service thread
    uint64_t _traj_next_id = 1;
    std::map<uint64_t, TrajPtr> _traj_results;   // ended, not yet fetched
    std::deque<uint64_t> _traj_result_order;     // ids of _traj_results, oldest end first
    std::deque<uint64_t> _traj_evicted;          // ids dropped unfetched (last TRAJ_MAX_EVICTED_IDS)
    size_t _traj_bytes_in_use = 0;

};

}
