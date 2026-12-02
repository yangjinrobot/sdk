#include "mimic_control_fight_mode_policy_runner.hpp"

#include <cassert>
#include <cmath>
#include <string>

namespace {

void Check(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

RobotBasicState NominalState(const VecXf& position) {
    RobotBasicState state{};
    state.base_rpy.setZero();
    state.base_rot_mat = Mat3f::Identity();
    state.base_omega.setZero();
    state.joint_pos = position;
    state.joint_vel = VecXf::Zero(position.size());
    return state;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        Check(argc == 2, "usage: test_fight_policy POLICY_DIRECTORY");
        MimicControlFightModePolicyRunner runner(
            RobotName::CR1STANDARD, argv[1]);
        Check(runner.decimation_ == 20, "fight policy must run at 50 Hz");
        Check(runner.FrameCount() == 1180, "fight frame count mismatch");
        Check(
            runner.Observation().size() == 111,
            "fight observation size mismatch");
        Check(runner.JointKp().size() == 21, "fight kp size mismatch");
        Check(runner.JointKd().size() == 21, "fight kd size mismatch");
        Check(
            runner.DefaultJointPosition().allFinite(),
            "fight default position is not finite");

        const RobotBasicState state =
            NominalState(runner.DefaultJointPosition());
        UserCommand command{};
        command.target_mode =
            RobotMotionState::MimicControl_Fight_Mode;
        for (int step = 0; step < 5; ++step) {
            const RobotAction action =
                runner.GetRobotAction(state, command);
            Check(
                action.goal_joint_pos.size() == 21,
                "fight action size mismatch");
            Check(
                action.goal_joint_pos.allFinite(),
                "fight action is not finite");
            Check(
                action.goal_joint_vel.isZero() &&
                    action.tau_ff.isZero(),
                "fight feed-forward command must be zero");
            Check(
                action.kp.isApprox(runner.JointKp()) &&
                    action.kd.isApprox(runner.JointKd()),
                "fight PD gains mismatch");
            if (step == 0) {
                const VecXf& observation = runner.Observation();
                Check(
                    observation.size() == 111,
                    "fight observation layout size mismatch");
                Check(
                    observation.segment<3>(42).isApprox(
                        Vec3f(0.0f, 0.0f, -1.0f)),
                    "projected gravity offset mismatch");
                Check(
                    observation.segment<3>(45).isZero(),
                    "base angular velocity offset mismatch");
                Check(
                    observation.segment(48, 21).isZero(),
                    "joint position offset mismatch");
                Check(
                    observation.segment(69, 21).isZero(),
                    "joint velocity offset mismatch");
                Check(
                    observation.segment(90, 21).isZero(),
                    "last action offset mismatch");
            }
        }
        Check(runner.Frame() == 5, "fight frame did not advance");
        Check(
            !runner.IsMotionFinished(),
            "fight ended too early");

        static_assert(
            RobotMotionState::MimicControl_Fight_Mode == 0x11014);
        UserCommand allowed{};
        allowed.target_mode =
            RobotMotionState::MimicControl_Fight_Mode;
        Check(
            CanRequestMimicControlFight(
                RobotMotionState::RLControl_Stand_Mode, allowed),
            "fight request from RL stand was rejected");
        Check(
            IsMjlabControlWalk2RunExitMotionState(
                RobotMotionState::MimicControl_Fight_Mode),
            "fight must be a valid mjrun exit");
        allowed.safe_control_mode = 1;
        Check(
            !CanRequestMimicControlFight(
                RobotMotionState::RLControl_Stand_Mode, allowed),
            "fight request accepted an active safety mode");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
