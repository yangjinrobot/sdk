#pragma once

#include "rl_control_stand_mode_policy_runner.hpp"

#include <memory>

// Standard upper-body gesture planner on top of the existing RL Stand policy.
// The Stand actor owns waist/legs and balance; this runner replaces only the
// two four-joint arms. PRO wrist joints are intentionally ignored.
class RLControlStandUpperBodyModePolicyRunner final : public PolicyRunnerBase {
public:
    enum class Gesture {
        Talking,
        RightPlease,
        SaluteRight,
        SaluteLeft,
        LeftPlease,
    };

    static constexpr double kGestureDuration = 3.0;
    static constexpr double kLoweringDuration = 2.4;
    static constexpr float kLoweredTolerance = 0.15f;
    static constexpr double kSwingRamp = 0.5;
    static constexpr double kSwingPeriod = 8.0;

    explicit RLControlStandUpperBodyModePolicyRunner(
        Gesture gesture,
        RobotName robot = RobotName::CR1STANDARD,
        const std::filesystem::path& stand_policy_path =
            RLControlStandModePolicyRunner::DefaultPolicyPath());

    void SetGesture(Gesture gesture);
    void RequestArmLowering();
    void CancelArmLowering();
    bool IsArmLoweringComplete() const;

    void OnEnter() override;
    void OnExit() override;
    void DisplayPolicyInfo() override;
    RobotAction GetRobotAction(
        const RobotBasicState& state,
        const UserCommand& command) override;

    static Vec4f ArmPoseAt(
        const Vec4f& start, const Vec4f& target, double elapsed);
    static Vec4f TalkingPoseAt(
        const Vec4f& start, const Vec4f& target,
        double elapsed, float yaw_centre_deg, float yaw_sign);
    static Vec4f RightSalutePoseAt(
        const Vec4f& start, double elapsed);
    static Vec4f LeftGesturePose();
    static Vec4f LeftLoweredPose();
    static Vec4f RightLoweredPose();

private:
    std::shared_ptr<RLControlStandModePolicyRunner> stand_policy_;
    Gesture gesture_;
    Vec4f left_start_ = Vec4f::Zero();
    Vec4f right_start_ = Vec4f::Zero();
    Vec4f lowering_start_left_ = Vec4f::Zero();
    Vec4f lowering_start_right_ = Vec4f::Zero();
    double elapsed_ = 0.0;
    double lowering_elapsed_ = 0.0;
    bool initialized_ = false;
    bool lowering_requested_ = false;
    bool lowering_started_ = false;
    bool lowering_complete_ = false;

    double StepDt() const;
    void StartLowering(const RobotBasicState& state);
    void ApplyGesture(
        RobotAction& action, const RobotBasicState& state);
    void ApplyLowering(
        RobotAction& action, const RobotBasicState& state);
    void UpdateLoweringCompletion(const RobotBasicState& state);
};
