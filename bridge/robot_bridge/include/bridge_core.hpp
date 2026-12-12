// bridge_core.hpp ------------------------------------------------------------
#pragma once

#include "rclcpp/rclcpp.hpp"
#include "bridge_interface/msg/active_gains.hpp"
#include "bridge_interface/msg/robot_cmd.hpp"
#include "bridge_interface/msg/low_cmd.hpp"
#include "bridge_interface/msg/low_state.hpp"
#include "bridge_interface/msg/imu_state.hpp"
#include "bridge_interface/msg/robot_state.hpp"
#include "bridge_interface/srv/set_default_position.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/string.hpp"
#include "low_level_controller/controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "joint.hpp"
#include "estop.hpp"

#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <limits>
#include <mutex>
#include <thread>
#include <cmath>
#include <algorithm>
#include <cassert>
#include <stdexcept>

namespace sairol_bridge
{ 
    // Thrown by BridgeCore's constructor when the parameters do not load; main() exits 1.
    struct ConfigError : std::runtime_error
    {
        using std::runtime_error::runtime_error;
    };

    struct CmdParams
    {
        float_t q_0{0}, q_1{0};
        float_t dq_0{0}, dq_1{0};
        float_t tau_0{0}, tau_1{0};
        float_t kp_0{0}, kp_1{0};
        float_t kd_0{0}, kd_1{0};
    };

    class BridgeCore
    {
    public:
        explicit BridgeCore(rclcpp::Node::SharedPtr node);
        virtual ~BridgeCore();

        rclcpp::Node::SharedPtr nh;

        void start();
        virtual void stop();

    protected:
        bool loadParameters_();
        // Sets override_keys, then checks every override.<joint>.<key> and applies it over the loaded
        // joints_ (docs/estop.md, Overrides); false logs the one refusal. The parameters stay as loaded.
        bool loadOverrides_();
        // motor_pd and every name in controllers_allowed; false names the one that does not load.
        bool loadControllers_();
        // mutex_ held. The tick's controller from the next tick on; /low_level_controller on a change.
        void useController_(const std::string &name);
        // mutex_ held. The /robot_cmd stream ends: motor_pd until the next stream.
        void endStream_();
        void calculateInterpolationParams_(float_t duration,
                                           float_t interpolation_order,
                                           bool hold_position = false);
        // mutex_ held: calculateInterpolationParams_ for a caller that changes more in the same hold.
        // from_cmd: lowCommandDesired_ holds a /robot_cmd's gains.
        void interpolationParams_(float_t duration, float_t interpolation_order, bool hold_position,
                                  bool from_cmd = false);

        void robotCmdCallBack_(bridge_interface::msg::RobotCmd::SharedPtr message);

        // Each robot bridge but X2 (which makes its own three) calls this after its wait
        // loops: DDS stores a call made during the wait and runs it once spin starts.
        // limp false: no /limp_control (H1, H1_2: no Gate 4, so q does not follow the hand at kp 0).
        void createArmingServices_(bool limp = true);

        void readyPositionControl_();
        void zeroPositionControl_();
        // Every joint to q at its config gains, dq and tau 0.
        void setPose_(const std::vector<double> &q);
        void update_();
        virtual void publishLowCommand_() = 0;
        // mutex_ held. Interpolation, gates 1-2, the controller, the tau_limit clamp, gate 4 into
        // frame_; false (invalidFrame_ set) if a field is not finite: send nothing.
        bool trackingFrame_();
        // Pure: each robot decides its hold (clamp, lastCommand_ seed). Has a body: H1, H1_2 call it.
        // Hold the measured pose, then ramp to default_cmd (ready_q_ if its size is off).
        virtual bool initControl_(bridge_interface::msg::RobotCmd default_cmd) = 0;
        bool checkCommand_(bridge_interface::msg::RobotCmd::SharedPtr robotCommand);

        // One motor's command, against one joint's limits. Rejects what cannot be
        // salvaged (NaN/Inf, absurd magnitudes) and clamps what can (kp, kd, dq,
        // tau), setting `clipped` when it did. Does not touch q: the body path bounds q by
        // implied torque in trackingFrame_ (G1, Go2, T1) or publishLowCommand_ (H1, H1_2, X2),
        // the hand path clamps it to [q_min, q_max] itself.
        bool checkMotorCmd_(bridge_interface::msg::MotorCmd &cmd,
                            const Joint &joint_info,
                            float_t kp_min, float_t kp_max,
                            float_t kd_min, float_t kd_max,
                            size_t index, bool &clipped);

        // checkState_ returns the fault the latest state shows, or None, and logs at most once a second. The X2 checkStateFreshness_ logs on every call.
        estop::Cause checkState_();
        // checkState_ calls checkStateFreshness_ without mutex_ held. A robot that has its own state streams overrides checkStateFreshness_.
        virtual bool checkStateFreshness_();
        virtual void finishControl_() = 0;

        // E-stop (docs/estop.md): enterStop_, from any thread. H1/H1_2 IMU and remote stops and X2 /stop_control skip it.
        bool loadEstopParameters_();
        void enterStop_(estop::Cause cause);
        // The only way the arming services start control: refused while latched, on a
        // checkState_ fault, and without the remote when estop.require_remote.
        // limp: ARMED limp, /robot_cmd dropped until start_control, Ready or Zero.
        bool armControl_(bridge_interface::msg::RobotCmd default_cmd, std::string &why, bool limp = false);
        // False only when estop.require_remote and the remote is not present.
        bool remoteAllowsArming_(std::string &why);
        // A remote header within REMOTE_TIMEOUT_S; with remoteOnEventsOnly_, any message so far.
        bool remotePresent_();
        // Robot-specific arming refusals. Default: none.
        virtual bool robotAllowsArming_(std::string &why) { (void)why; return true; }
        // Every arming service and Ready/Zero while ARMED: remote, robot link, robot-specific.
        bool armingGates_(std::string &why);

        // /robot_link (docs/estop.md). A robot that feeds it calls startLinkWatch_ after its
        // startup waits, then noteLink_ with each state's tick. Executor thread only.
        void startLinkWatch_();
        void noteLink_(uint32_t tick);
        void pollLink_();
        void publishLink_();
        void clearLink_();   // after a successful /estop_reset or arming
        // False once the robot restarted under this bridge: only a new bridge releases /lowcmd.
        bool linkAllowsArming_(std::string &why);
        // A robot-specific fault still present, for /estop_reset. Default: none.
        virtual estop::Cause robotFault_() { return estop::Cause::None; }
        // Called by update_() with mutex_ held, while stopped. Default: silent.
        virtual void publishStopCommand_() {}
        void syncLatchFlags_();   // mutex_ held
        std::string describeState_();
        std::string stateText_();   // mutex_ held: latch_.describe, ARMED limp while limp_
        // mutex_ held for every state change, so two threads cannot publish out of order.
        void publishBridgeState_(const std::string &state);
        // mutex_ held. config (or override, per joint), robot_cmd, damp or limp.
        std::string gainSource_();
        // mutex_ held. /active_gains now; the 2 Hz timer calls it.
        void publishActiveGains_();
        // mutex_ held. /active_gains if gainSource_ changed; every state change calls it.
        void noteGainSource_();
        // True while a robot damps outside the latch (X2). Called with mutex_ held.
        virtual bool robotDamps_() { return false; }
        // /robot_state from currentState_ and imu_, mutex_ held; the robot's state handler fills
        // remote and publishes it on robotStatePublisher_ after unlocking.
        bridge_interface::msg::RobotState robotState_(uint32_t tick);
        // Stores keys in remoteKeys_ and enters the stop on a combo onset. Executor thread only.
        void noteRemoteKeys_(uint16_t keys);
        // LowState.wireless_remote (Unitree G1, Go2): keys, header, e-stop onset, sticks into state.remote.
        // Call after robotState_; the robot's state handler publishes state.
        void remoteFromLowState_(const uint8_t *raw, size_t size, bridge_interface::msg::RobotState &state);


        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stopControlService_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr readyPositionService_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zeroPositionService_;
        rclcpp::Service<bridge_interface::srv::SetDefaultPosition>::SharedPtr startControlService_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr limpControlService_;
        rclcpp::Subscription<bridge_interface::msg::RobotCmd>::SharedPtr desiredSubscriber_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estopDampService_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estopHoldService_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estopResetService_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr bridgeStatePublisher_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr robotLinkPublisher_;   // null: no link watch
        rclcpp::Publisher<bridge_interface::msg::RobotState>::SharedPtr robotStatePublisher_;
        rclcpp::Publisher<bridge_interface::msg::ActiveGains>::SharedPtr activeGainsPublisher_;
        rclcpp::TimerBase::SharedPtr activeGainsTimer_;
        rclcpp::TimerBase::SharedPtr linkTimer_;
        estop::LinkWatch link_;   // executor thread only

        std::vector<Joint> joints_;
        std::vector<std::string> jointNames_;   // joints_' names, for /robot_state
        std::vector<CmdParams> cmdParams_;
        std::vector<double> ready_q_;
        float_t cmdInterpOrder_{0.0};

        bridge_interface::msg::RobotCmd lowCommandDesired_;
        bridge_interface::msg::LowCmd lastCommand_;
        bridge_interface::msg::LowState currentState_;
        bridge_interface::msg::ImuState imu_;

        // Every safety timer stamps and compares on this clock: a wall-clock step must not blind it.
        rclcpp::Clock steadyClock_{RCL_STEADY_TIME};
        rclcpp::Time last_state_time_;

        std::thread controlThread_;
        std::mutex mutex_;
        double tStart_, tFinal_;   // guarded by mutex_
        std::atomic<double> tValid_{0.0};   // written under mutex_; update_() reads it without
        const float_t INF_{std::numeric_limits<float>::infinity()};

        int numJoint_{0};
        int emptyJointIndex_{0};
        float_t duration_{1.0};
        float_t controlDt_{0.002};

        float_t upper_limbs_kp_min_{0}, upper_limbs_kp_max_{0};
        float_t upper_limbs_kd_min_{0}, upper_limbs_kd_max_{0};
        float_t lower_limbs_kp_min_{0}, lower_limbs_kp_max_{0};
        float_t lower_limbs_kd_min_{0}, lower_limbs_kd_max_{0};

        bool torqueControl_{false};   // H1, H1_2, X2 only
        // The loader outlives the controllers it made: members are destroyed in reverse order.
        std::unique_ptr<pluginlib::ClassLoader<low_level_controller::Controller>> controllerLoader_;
        // motor_pd and every name in controllers_allowed, made at start: no library load in the loop.
        std::map<std::string, std::shared_ptr<low_level_controller::Controller>> controllers_;
        std::shared_ptr<low_level_controller::Controller> controller_;   // the tick's; mutex_
        std::string controllerName_;   // mutex_
        std::string stream_;   // mutex_: the stream's controller, empty when no stream runs
        std::atomic<bool> arming_{false};   // armControl_ runs: a /robot_cmd starts no stream
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controllerPublisher_;   // /low_level_controller
        low_level_controller::State controllerState_;   // control thread only, sized once
        std::vector<low_level_controller::MotorCommand> target_, frame_;   // control thread only, sized once
        std::atomic<bool> controlStarted_{false};   // tracking /robot_cmd
        bool receivedCmd_{false}; // Whether the control is initialized
        // Set at start: the robot maps its parallel joints to their motors (T1 parallel_ankle_mapping).
        bool robotMapsParallelJoints_{false};
        bool limp_{false};   // mutex_: armed by /limp_control, frames ramp to kp, kd, tau 0
        bool gainsFromCmd_{false};   // mutex_: the ramp's gains are a /robot_cmd's
        std::string lastGainSource_;   // mutex_: the last /active_gains'
        float_t imu_rpy_threshold_{1.0}; // Threshold for IMU roll/pitch in radians

        // E-stop. latch_ and holdQ_ are guarded by mutex_; the atomics mirror
        // latch_ for readers that must not lock.
        estop::Config estopConfig_;
        const estop::KeyTable *keyTable_{&estop::unitreeKeys()};   // estop.remote_keys
        estop::SafetyLatch latch_;
        std::vector<float_t> holdQ_;
        std::atomic<bool> latched_{false};
        std::atomic<bool> stopPublishing_{false};
        std::atomic<uint16_t> remoteKeys_{0};
        estop::Cause lastRemote_{estop::Cause::None};   // executor thread only
        std::atomic<double> lastRemoteHeader_{-1e9};   // steadyClock_ seconds; set by the robot's state handler
        bool remoteOnEventsOnly_{false};   // the remote sends on events, not on a clock (T1); set in the constructor
        estop::Cause lastFault_{estop::Cause::None};   // control thread only
        bool invalidFrame_{false};   // control thread only: publishLowCommand_ sent nothing (field not finite, or the T1 ankle map failed)


        virtual void stopControlServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void readyPositionControlServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                            std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void zeroPositionControlServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                           std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        // After a granted Ready, on the executor thread: appended to its reply. Default: nothing more moves.
        virtual std::string afterReadyPose_() { return ""; }

        // Ready and zero: the arming checks, then a ramp to q over duration_.
        void movePose_(const std::string &name, const std::vector<double> &q,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void startControlServiceCB_(const std::shared_ptr<bridge_interface::srv::SetDefaultPosition::Request> request,
                                          std::shared_ptr<bridge_interface::srv::SetDefaultPosition::Response> response);

        // armControl_ into kp 0, kd 0, tau 0 over duration_: joints move by hand, the e-stop stays active.
        void limpControlServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void estopDampServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void estopHoldServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void estopResetServiceCB_(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    };

} // namespace sairol_bridge