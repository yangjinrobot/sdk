#include "rl_control_stand_upper_body_mode_policy_runner.hpp"

#include <cassert>
#include <cmath>
#include <stdexcept>

namespace {

constexpr float kTolerance = 2e-5f;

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

void SetArms(
    RobotBasicState& state,
    const Vec4f& left, const Vec4f& right) {
    state.joint_pos.segment<4>(1) = left;
    state.joint_pos.segment<4>(5) = right;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        Check(
            argc == 2,
            "usage: test_rl_control_stand_upper_body STAND_POLICY");
        static_assert(
            RobotMotionState::RLControl_StandTalking_Mode == 0x11015);
        static_assert(
            RobotMotionState::RLControl_StandRightPlease_Mode == 0x11016);
        static_assert(
            RobotMotionState::RLControl_StandSalute_Mode == 0x11017);
        static_assert(
            RobotMotionState::RLControl_StandSaluteLeftArm_Mode == 0x11019);
        static_assert(
            RobotMotionState::RLControl_StandLeftPlease_Mode == 0x1101A);

        RLControlStandUpperBodyModePolicyRunner runner(
            RLControlStandUpperBodyModePolicyRunner::Gesture::Talking,
            RobotName::CR1STANDARD, argv[1]);
        Check(runner.decimation_ == 20, "gesture must run at 50 Hz");

        VecXf position = VecXf::Zero(21);
        RobotBasicState state = NominalState(position);
        SetArms(
            state,
            RLControlStandUpperBodyModePolicyRunner::LeftLoweredPose(),
            RLControlStandUpperBodyModePolicyRunner::RightLoweredPose());
        UserCommand command{};
        command.target_mode =
            RobotMotionState::RLControl_StandTalking_Mode;

        runner.OnEnter();
        for (int step = 0; step < 4; ++step) {
            const RobotAction action =
                runner.GetRobotAction(state, command);
            Check(
                action.goal_joint_pos.allFinite(),
                "gesture action is not finite");
            Check(
                action.goal_joint_vel.isZero() &&
                    action.tau_ff.isZero(),
                "gesture feed-forward command must be zero");
        }

        const Vec4f start = Vec4f::Zero();
        const Vec4f target = runner.LeftGesturePose();
        Check(
            (runner.ArmPoseAt(start, target, 0.0) - start)
                    .norm() < kTolerance,
            "arm plan must start at the measured pose");
        Check(
            (runner.ArmPoseAt(start, target, 3.0) - target)
                    .norm() < kTolerance,
            "arm plan must reach its target after 3 s");
        const Vec4f wave_a =
            runner.TalkingPoseAt(start, target, 3.5, 15.0f, -1.0f);
        const Vec4f wave_b =
            runner.TalkingPoseAt(start, target, 5.5, 15.0f, -1.0f);
        Check(
            (wave_a - wave_b).norm() > 1e-3f,
            "talking gesture must keep swinging");

        const Vec4f salute =
            runner.RightSalutePoseAt(start, 3.0);
        Check(
            std::abs(salute(1) + 100.0f * 3.14159265f / 180.0f) <
                1e-4f,
            "right salute target differs from PRO plan");

        runner.RequestArmLowering();
        for (int step = 0; step < 121; ++step) {
            const RobotAction action =
                runner.GetRobotAction(state, command);
            SetArms(
                state,
                action.goal_joint_pos.segment<4>(1),
                action.goal_joint_pos.segment<4>(5));
        }
        Check(
            runner.IsArmLoweringComplete(),
            "arm lowering did not complete");

        UserCommand request{};
        request.target_mode =
            RobotMotionState::RLControl_StandLeftPlease_Mode;
        Check(
            CanRequestUpperBodyGesture(
                RobotMotionState::AmpControl_NiRenWalk_Mode, request),
            "gesture request from RL mode was rejected");
        Check(
            !CanRequestUpperBodyGesture(
                RobotMotionState::RLControl_Stand_Mode, request),
            "gesture request from RL Stand was accepted");
        Check(
            !CanRequestUpperBodyGesture(
                RobotMotionState::RLControl_StandTalking_Mode, request),
            "gesture-to-gesture request was accepted");
        Check(
            !CanRequestUpperBodyGesture(
                RobotMotionState::MimicControl_Kneel_Mode, request),
            "gesture request from kneel was accepted");
        request.safe_control_mode = 1;
        Check(
            !CanRequestUpperBodyGesture(
                RobotMotionState::AmpControl_NiRenWalk_Mode, request),
            "gesture request accepted an active safety mode");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
