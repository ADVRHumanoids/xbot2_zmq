#include <xbot2/rt_plugin/control_plugin.h>
#include <xbot2/system/thread.h>
#include <yaml-cpp/yaml.h>
#include <zmq.hpp>
#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <cmath>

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
    void on_close() override;

    ~ZmqIO();

private:

    void publish_state();
    void recv_cmd_v3();

    // Request/reply service. Runs on _service_thread, which is the only user of
    // req_resp_socket and of getPluginState() (xbot2 service clients must be
    // called from the thread that created them).
    void service_loop();
    void stop_service_thread();
    std::string handle_request(const std::string& req_str, Journal& j);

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

};

}
