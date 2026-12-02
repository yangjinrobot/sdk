#include "rl_control_stand_upper_body_mode_policy_runner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

constexpr float kPi = 3.14159265358979323846f;

float QuinticBlend(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

Vec4f Degrees(float a, float b, float c, float d) {
    Vec4f result;
    result << a, b, c, d;
    return result * (kPi / 180.0f);
}

Vec4f SegmentPose(
    const Vec4f& start, const Vec4f& target,
    double elapsed, double begin, double end) {
    if (elapsed <= begin) return start;
    if (elapsed >= end) return target;
    const float t = static_cast<float>(
        (elapsed - begin) / (end - begin));
    return start + QuinticBlend(t) * (target - start);
}

}  // namespace

RLControlStandUpperBodyModePolicyRunner::
    RLControlStandUpperBodyModePolicyRunner(
        Gesture gesture, RobotName robot,
        const std::filesystem::path& stand_policy_path)
    : PolicyRunnerBase("rl_control_stand_upper_body_mode", robot),
      stand_policy_(
          std::make_shared<RLControlStandModePolicyRunner>(
              robot, stand_policy_path)),
      gesture_(gesture) {
    decimation_ = stand_policy_->decimation_;
}

void RLControlStandUpperBodyModePolicyRunner::SetGesture(
    Gesture gesture) {
    gesture_ = gesture;
    initialized_ = false;
    elapsed_ = 0.0;
    CancelArmLowering();
}

double RLControlStandUpperBodyModePolicyRunner::StepDt() const {
    return decimation_ * 0.001;
}

void RLControlStandUpperBodyModePolicyRunner::OnEnter() {
    stand_policy_->OnEnter();
    initialized_ = false;
    elapsed_ = 0.0;
    CancelArmLowering();
}

void RLControlStandUpperBodyModePolicyRunner::OnExit() {
    stand_policy_->OnExit();
}

void RLControlStandUpperBodyModePolicyRunner::DisplayPolicyInfo() {
    std::cout << "[rl_control_stand_upper_body_mode] "
              << "Stand lower body + 8-joint upper-body planner, "
              << "50 Hz\n";
}

void RLControlStandUpperBodyModePolicyRunner::RequestArmLowering() {
    lowering_requested_ = true;
}

void RLControlStandUpperBodyModePolicyRunner::CancelArmLowering() {
    lowering_requested_ = false;
    lowering_started_ = false;
    lowering_complete_ = false;
    lowering_elapsed_ = 0.0;
    lowering_start_left_.setZero();
    lowering_start_right_.setZero();
}

bool RLControlStandUpperBodyModePolicyRunner::IsArmLoweringComplete() const {
    return lowering_complete_;
}

Vec4f RLControlStandUpperBodyModePolicyRunner::ArmPoseAt(
    const Vec4f& start, const Vec4f& target, double elapsed) {
    return SegmentPose(
        start, target, elapsed, 0.0, kGestureDuration);
}

Vec4f RLControlStandUpperBodyModePolicyRunner::TalkingPoseAt(
    const Vec4f& start, const Vec4f& target,
    double elapsed, float yaw_centre_deg, float yaw_sign) {
    Vec4f pose = ArmPoseAt(start, target, elapsed);
    const double swing = elapsed - kGestureDuration;
    if (swing <= 0.0) return pose;
    const float wave = std::sin(
        static_cast<float>(2.0 * kPi * swing / kSwingPeriod));
    const float ramp = static_cast<float>(
        std::min(swing / kSwingRamp, 1.0));
    const float envelope = QuinticBlend(ramp);
    const float yaw = yaw_centre_deg + yaw_sign * 15.0f * wave;
    const float elbow = -2.5f + 12.5f * wave;
    pose(2) = (1.0f - envelope) * pose(2) +
              envelope * yaw * kPi / 180.0f;
    pose(3) = (1.0f - envelope) * pose(3) +
              envelope * elbow * kPi / 180.0f;
    return pose;
}

Vec4f RLControlStandUpperBodyModePolicyRunner::RightSalutePoseAt(
    const Vec4f& start, double elapsed) {
    const Vec4f chest = Degrees(-10.0f, -40.0f, 20.0f, -20.0f);
    const Vec4f lift = Degrees(-20.0f, -75.0f, -15.0f, -30.0f);
    const Vec4f salute = Degrees(-22.0f, -100.0f, -63.0f, -35.0f);
    if (elapsed < 1.2) {
        return SegmentPose(start, chest, elapsed, 0.0, 1.2);
    }
    if (elapsed < 2.2) {
        return SegmentPose(chest, lift, elapsed, 1.2, 2.2);
    }
    return SegmentPose(lift, salute, elapsed, 2.2, 3.0);
}

Vec4f RLControlStandUpperBodyModePolicyRunner::LeftGesturePose() {
    return Degrees(-27.0f, 11.0f, 11.0f, 15.0f);
}

Vec4f RLControlStandUpperBodyModePolicyRunner::LeftLoweredPose() {
    Vec4f result;
    result << 0.0f, 0.22f, 0.0f, 1.2f;
    return result;
}

Vec4f RLControlStandUpperBodyModePolicyRunner::RightLoweredPose() {
    Vec4f result;
    result << 0.0f, -0.22f, 0.0f, 1.2f;
    return result;
}

void RLControlStandUpperBodyModePolicyRunner::StartLowering(
    const RobotBasicState& state) {
    if (lowering_started_) return;
    lowering_start_left_ = state.joint_pos.segment<4>(1);
    lowering_start_right_ = state.joint_pos.segment<4>(5);
    lowering_elapsed_ = 0.0;
    lowering_started_ = true;
    lowering_complete_ = false;
}

void RLControlStandUpperBodyModePolicyRunner::ApplyGesture(
    RobotAction& action, const RobotBasicState& state) {
    if (!initialized_) {
        left_start_ = state.joint_pos.segment<4>(1);
        right_start_ = state.joint_pos.segment<4>(5);
        initialized_ = true;
    }

    switch (gesture_) {
        case Gesture::Talking: {
            const Vec4f left_target =
                Degrees(-15.0f, 10.0f, 0.0f, 0.0f);
            const Vec4f right_target =
                Degrees(-15.0f, -10.0f, 0.0f, 0.0f);
            action.goal_joint_pos.segment<4>(1) =
                TalkingPoseAt(
                    left_start_, left_target, elapsed_,
                    15.0f, -1.0f);
            action.goal_joint_pos.segment<4>(5) =
                TalkingPoseAt(
                    right_start_, right_target, elapsed_,
                    -15.0f, 1.0f);
            break;
        }
        case Gesture::RightPlease: {
            const Vec4f left_target =
                Degrees(-31.0f, -4.0f, -42.0f, 51.0f);
            const Vec4f right_target =
                Degrees(-20.0f, -21.0f, -45.0f, 40.0f);
            action.goal_joint_pos.segment<4>(1) =
                ArmPoseAt(left_start_, left_target, elapsed_);
            action.goal_joint_pos.segment<4>(5) =
                ArmPoseAt(right_start_, right_target, elapsed_);
            break;
        }
        case Gesture::SaluteRight:
            action.goal_joint_pos.segment<4>(1) = left_start_;
            action.goal_joint_pos.segment<4>(5) =
                RightSalutePoseAt(right_start_, elapsed_);
            break;
        case Gesture::SaluteLeft:
            action.goal_joint_pos.segment<4>(1) =
                ArmPoseAt(
                    left_start_, LeftGesturePose(), elapsed_);
            action.goal_joint_pos.segment<4>(5) = right_start_;
            break;
        case Gesture::LeftPlease: {
            const Vec4f left_target =
                Degrees(-27.0f, 24.0f, 36.0f, 62.0f);
            const Vec4f right_target =
                Degrees(-18.0f, -10.0f, 37.0f, 9.0f);
            action.goal_joint_pos.segment<4>(1) =
                ArmPoseAt(left_start_, left_target, elapsed_);
            action.goal_joint_pos.segment<4>(5) =
                ArmPoseAt(right_start_, right_target, elapsed_);
            break;
        }
    }
    elapsed_ += StepDt();
}

void RLControlStandUpperBodyModePolicyRunner::ApplyLowering(
    RobotAction& action, const RobotBasicState& state) {
    StartLowering(state);
    const float t = static_cast<float>(
        std::clamp(
            lowering_elapsed_ / kLoweringDuration, 0.0, 1.0));
    const float blend = QuinticBlend(t);
    action.goal_joint_pos.segment<4>(1) =
        lowering_start_left_ +
        blend * (LeftLoweredPose() - lowering_start_left_);
    action.goal_joint_pos.segment<4>(5) =
        lowering_start_right_ +
        blend * (RightLoweredPose() - lowering_start_right_);
    lowering_elapsed_ += StepDt();
}

void RLControlStandUpperBodyModePolicyRunner::
    UpdateLoweringCompletion(const RobotBasicState& state) {
    const float t = static_cast<float>(
        lowering_elapsed_ / kLoweringDuration);
    const bool reference_finished = t >= 1.0f;
    const bool left_finished =
        (state.joint_pos.segment<4>(1) - LeftLoweredPose())
            .cwiseAbs()
            .maxCoeff() <= kLoweredTolerance;
    const bool right_finished =
        (state.joint_pos.segment<4>(5) - RightLoweredPose())
            .cwiseAbs()
            .maxCoeff() <= kLoweredTolerance;
    lowering_complete_ =
        reference_finished && left_finished && right_finished;
}

RobotAction RLControlStandUpperBodyModePolicyRunner::GetRobotAction(
    const RobotBasicState& state, const UserCommand& command) {
    if (state.joint_pos.size() != 21 ||
        state.joint_vel.size() != 21 ||
        !state.joint_pos.allFinite() ||
        !state.joint_vel.allFinite()) {
        throw std::runtime_error(
            "rl_control_stand_upper_body_mode: invalid feedback");
    }
    UserCommand standing = command;
    standing.forward_vel_scale = 0.0f;
    standing.side_vel_scale = 0.0f;
    standing.turnning_vel_scale = 0.0f;
    RobotAction result =
        stand_policy_->GetRobotAction(state, standing);
    if (lowering_requested_) {
        ApplyLowering(result, state);
        UpdateLoweringCompletion(state);
        return result;
    }
    ApplyGesture(result, state);
    return result;
}
