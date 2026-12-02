#pragma once

#include "policy_runner_base.hpp"

#include <filesystem>
#include <vector>

// CR1 Standard 21-DOF closed-loop boxing policy.
// The ONNX graph embeds both the 1180-frame reference and the actor network.
class MimicControlFightModePolicyRunner final : public PolicyRunnerBase {
public:
    static constexpr int kJoints = 21;
    static constexpr int kObs = 111;
    static constexpr int kFrames = 1180;

    struct Reference {
        VecXf joint_pos;
        VecXf joint_vel;
    };

private:
    Ort::Env env_{ORT_LOGGING_LEVEL_ERROR, "mimic_control_fight_mode"};
    Ort::SessionOptions options_;
    Ort::Session session_{nullptr};
    Ort::MemoryInfo memory_{
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};
    std::filesystem::path policy_path_;
    std::vector<int> policy_to_robot_;
    std::vector<Reference> references_;
    VecXf default_;
    VecXf kp_;
    VecXf kd_;
    VecXf scale_;
    VecXf previous_action_;
    VecXf observation_;
    int frame_ = 0;
    bool holding_last_frame_ = false;

    const char* input_names_[2] = {"obs", "time_step"};

public:
    explicit MimicControlFightModePolicyRunner(
        RobotName robot_name = RobotName::CR1STANDARD,
        const std::filesystem::path& directory = DefaultPolicyDirectory());

    static std::filesystem::path DefaultPolicyDirectory();

    void DisplayPolicyInfo() override;
    void OnEnter() override;
    void OnExit() override {}

    bool IsMotionFinished() const override { return holding_last_frame_; }
    bool HoldingLastFrame() const { return holding_last_frame_; }
    int Frame() const { return frame_; }
    int FrameCount() const { return static_cast<int>(references_.size()); }
    const VecXf& Observation() const { return observation_; }
    const Reference& ReferenceAt(int frame) const { return references_.at(frame); }
    VecXf DefaultJointPosition() const { return ToRobot(default_); }
    VecXf JointKp() const { return ToRobot(kp_); }
    VecXf JointKd() const { return ToRobot(kd_); }
    VecXf ActionScale() const { return ToRobot(scale_); }

    RobotAction GetRobotAction(
        const RobotBasicState& robot, const UserCommand& command) override;

private:
    std::string Metadata(const char* key) const;
    VecXf MetadataVector(const char* key) const;
    void ValidateTensor(
        bool input, const char* name, const std::vector<int64_t>& shape) const;
    std::vector<Ort::Value> Infer(
        const VecXf& observation, int frame,
        const char* const* outputs, size_t count);
    std::string LoadManifest(const std::filesystem::path& directory);
    void BuildJointMapping(const std::filesystem::path& directory);
    void CacheReferences();
    Reference ReadReference(const std::vector<Ort::Value>& outputs) const;
    VecXf ToRobot(const VecXf& policy) const;
    void ValidateObservation(const RobotBasicState& robot) const;
    void FillObservation(
        const RobotBasicState& robot, const Reference& reference);
    RobotAction BuildRobotAction(const VecXf& action) const;
};
