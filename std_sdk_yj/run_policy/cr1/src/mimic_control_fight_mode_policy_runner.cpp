#include "mimic_control_fight_mode_policy_runner.hpp"

#include "json.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace {

std::vector<std::string> Split(const std::string& text) {
    std::vector<std::string> result;
    std::stringstream stream(text);
    std::string value;
    while (std::getline(stream, value, ',')) result.push_back(value);
    return result;
}

std::vector<std::string> ManifestStrings(
    const nlohmann::json& manifest, const char* key) {
    return manifest.at(key).get<std::vector<std::string>>();
}

VecXf ManifestVector(const nlohmann::json& manifest, const char* key) {
    const auto values = manifest.at(key).get<std::vector<float>>();
    if (values.size() != MimicControlFightModePolicyRunner::kJoints)
        throw std::runtime_error(
            std::string("Invalid fight manifest vector: ") + key);
    VecXf result = Eigen::Map<const VecXf>(
        values.data(), MimicControlFightModePolicyRunner::kJoints);
    if (!result.allFinite())
        throw std::runtime_error(
            std::string("Non-finite fight manifest vector: ") + key);
    return result;
}

void RequireClose(
    const VecXf& actual, const VecXf& expected, const char* key) {
    if ((actual - expected).cwiseAbs().maxCoeff() > 1e-6f)
        throw std::runtime_error(
            std::string("Fight ONNX/manifest mismatch: ") + key);
}

}  // namespace

MimicControlFightModePolicyRunner::MimicControlFightModePolicyRunner(
    RobotName robot_name, const std::filesystem::path& directory)
    : PolicyRunnerBase("mimic_control_fight_mode", robot_name),
      observation_(VecXf::Zero(kObs)) {
    if (robot_name != RobotName::CR1STANDARD)
        throw std::invalid_argument(
            "MimicControl_Fight_Mode requires CR1STANDARD / 21 DOF");
    decimation_ = 20;
    options_.SetIntraOpNumThreads(1);
    options_.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
    const std::string policy_file = LoadManifest(directory);
    policy_path_ = std::filesystem::canonical(directory / policy_file);
    session_ = Ort::Session(env_, policy_path_.c_str(), options_);
    if (session_.GetInputCount() != 2)
        throw std::runtime_error(
            "Fight policy requires obs and time_step inputs");
    ValidateTensor(true, "obs", {1, kObs});
    ValidateTensor(true, "time_step", {1, 1});
    ValidateTensor(false, "actions", {1, kJoints});
    ValidateTensor(false, "joint_pos", {1, kJoints});
    ValidateTensor(false, "joint_vel", {1, kJoints});
    BuildJointMapping(directory);
    CacheReferences();
    OnEnter();
}

std::filesystem::path
MimicControlFightModePolicyRunner::DefaultPolicyDirectory() {
    if (const char* path = std::getenv(
            "MIMIC_CONTROL_FIGHT_MODE_POLICY_DIR");
        path != nullptr && *path != '\0') {
        return path;
    }
#ifdef FIGHT_POLICY_SOURCE_DIR
    const std::filesystem::path source =
        std::filesystem::path(FIGHT_POLICY_SOURCE_DIR);
    if (std::filesystem::exists(source / "motion.json")) return source;
#endif
    return "/opt/robot/share/motion_master/policy/mimic/fight";
}

std::string MimicControlFightModePolicyRunner::Metadata(
    const char* key) const {
    Ort::AllocatorWithDefaultOptions allocator;
    auto value = session_.GetModelMetadata()
                     .LookupCustomMetadataMapAllocated(key, allocator);
    if (!value)
        throw std::runtime_error(
            std::string("Missing fight metadata: ") + key);
    return value.get();
}

VecXf MimicControlFightModePolicyRunner::MetadataVector(
    const char* key) const {
    const auto values = Split(Metadata(key));
    if (values.size() != kJoints)
        throw std::runtime_error(
            std::string("Invalid fight metadata width: ") + key);
    VecXf result(kJoints);
    for (int i = 0; i < kJoints; ++i) {
        size_t used = 0;
        result(i) = std::stof(values[i], &used);
        if (used != values[i].size())
            throw std::runtime_error(
                "Invalid numeric fight metadata");
    }
    if (!result.allFinite())
        throw std::runtime_error("Non-finite fight metadata");
    return result;
}

void MimicControlFightModePolicyRunner::ValidateTensor(
    bool input, const char* name,
    const std::vector<int64_t>& shape) const {
    Ort::AllocatorWithDefaultOptions allocator;
    const size_t count =
        input ? session_.GetInputCount() : session_.GetOutputCount();
    for (size_t i = 0; i < count; ++i) {
        auto actual_name = input
            ? session_.GetInputNameAllocated(i, allocator)
            : session_.GetOutputNameAllocated(i, allocator);
        if (std::string(actual_name.get()) != name) continue;
        auto type_info = input
            ? session_.GetInputTypeInfo(i)
            : session_.GetOutputTypeInfo(i);
        auto tensor = type_info.GetTensorTypeAndShapeInfo();
        if (tensor.GetElementType() !=
                ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            tensor.GetShape() != shape) {
            throw std::runtime_error(
                std::string("Invalid fight tensor: ") + name);
        }
        return;
    }
    throw std::runtime_error(
        std::string("Missing fight tensor: ") + name);
}

std::vector<Ort::Value> MimicControlFightModePolicyRunner::Infer(
    const VecXf& observation, int frame,
    const char* const* outputs, size_t count) {
    float time_step = static_cast<float>(frame);
    const std::array<int64_t, 2> obs_shape{1, observation.size()};
    const std::array<int64_t, 2> time_shape{1, 1};
    std::array<Ort::Value, 2> inputs{
        Ort::Value::CreateTensor<float>(
            memory_, const_cast<float*>(observation.data()),
            observation.size(), obs_shape.data(), obs_shape.size()),
        Ort::Value::CreateTensor<float>(
            memory_, &time_step, 1, time_shape.data(), time_shape.size())};
    return session_.Run(
        Ort::RunOptions{nullptr}, input_names_, inputs.data(),
        inputs.size(), outputs, count);
}

std::string MimicControlFightModePolicyRunner::LoadManifest(
    const std::filesystem::path& directory) {
    std::ifstream file(directory / "motion.json");
    if (!file)
        throw std::runtime_error(
            "Cannot open fight motion.json");
    nlohmann::json manifest;
    file >> manifest;
    const std::string policy_file =
        manifest.at("policy_file").get<std::string>();
    if (policy_file.empty())
        throw std::runtime_error("Fight manifest policy_file is empty");
    if (manifest.at("num_frames").get<int>() != kFrames)
        throw std::runtime_error("Fight manifest frame count mismatch");
    if (manifest.at("fps").get<double>() != 50.0)
        throw std::runtime_error("Fight policy must run at 50 Hz");
    if (manifest.at("num_joints").get<int>() != kJoints)
        throw std::runtime_error("Fight policy must use 21 joints");
    if (!manifest.at("hold_last_frame").get<bool>())
        throw std::runtime_error("Fight policy must hold its last frame");
    return policy_file;
}

void MimicControlFightModePolicyRunner::BuildJointMapping(
    const std::filesystem::path& directory) {
    std::ifstream file(directory / "motion.json");
    nlohmann::json manifest;
    file >> manifest;

    const std::vector<std::string> sdk_names{
        "waist_yaw_joint",
        "left_shoulder_pitch_joint",
        "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",
        "left_elbow_pitch_joint",
        "right_shoulder_pitch_joint",
        "right_shoulder_roll_joint",
        "right_shoulder_yaw_joint",
        "right_elbow_pitch_joint",
        "left_hip_pitch_joint",
        "left_hip_roll_joint",
        "left_hip_yaw_joint",
        "left_knee_pitch_joint",
        "left_ankle_pitch_joint",
        "left_ankle_roll_joint",
        "right_hip_pitch_joint",
        "right_hip_roll_joint",
        "right_hip_yaw_joint",
        "right_knee_pitch_joint",
        "right_ankle_pitch_joint",
        "right_ankle_roll_joint"};
    const auto names = Split(Metadata("joint_names"));
    if (names.size() != kJoints)
        throw std::runtime_error("Fight policy metadata requires 21 joints");
    if (ManifestStrings(manifest, "joint_names") != names)
        throw std::runtime_error(
            "Fight joint order differs from manifest");

    std::vector<bool> seen(kJoints, false);
    for (const auto& name : names) {
        auto it = std::find(sdk_names.begin(), sdk_names.end(), name);
        if (it == sdk_names.end())
            throw std::runtime_error(
                "Unknown fight joint: " + name);
        const int index = static_cast<int>(it - sdk_names.begin());
        if (seen[index])
            throw std::runtime_error(
                "Duplicate fight joint: " + name);
        seen[index] = true;
        policy_to_robot_.push_back(index);
    }

    const VecXf metadata_default = MetadataVector("default_joint_pos");
    const VecXf metadata_scale = MetadataVector("action_scale");
    MetadataVector("joint_stiffness");
    MetadataVector("joint_damping");
    default_ = ManifestVector(manifest, "default_joint_pos");
    kp_ = ManifestVector(manifest, "joint_stiffness");
    kd_ = ManifestVector(manifest, "joint_damping");
    scale_ = ManifestVector(manifest, "action_scale");
    if ((kp_.array() <= 0).any() || (kd_.array() < 0).any() ||
        (scale_.array() <= 0).any()) {
        throw std::runtime_error("Invalid fight gains or action scale");
    }
    if ((metadata_default - default_).cwiseAbs().maxCoeff() > 1e-6f)
        throw std::runtime_error(
            "Fight ONNX/manifest mismatch: default_joint_pos");
    if ((metadata_scale - scale_).cwiseAbs().maxCoeff() > 0.00051f)
        throw std::runtime_error(
            "Fight ONNX/manifest mismatch: action_scale");

    const auto body_names = Split(Metadata("body_names"));
    if (ManifestStrings(manifest, "body_names") != body_names)
        throw std::runtime_error(
            "Fight body order differs from manifest");
    if (Metadata("anchor_body_name") !=
        manifest.at("anchor_body_name").get<std::string>()) {
        throw std::runtime_error("Fight anchor body mismatch");
    }
    if (std::find(
            body_names.begin(), body_names.end(), "base_link") ==
        body_names.end()) {
        throw std::runtime_error("Fight policy has no base_link");
    }
}

void MimicControlFightModePolicyRunner::CacheReferences() {
    const char* ref_outputs[] = {"joint_pos", "joint_vel"};
    references_.reserve(kFrames);
    for (int frame = 0; frame < kFrames; ++frame) {
        auto outputs = Infer(observation_, frame, ref_outputs, 2);
        references_.push_back(ReadReference(outputs));
    }
}

MimicControlFightModePolicyRunner::Reference
MimicControlFightModePolicyRunner::ReadReference(
    const std::vector<Ort::Value>& outputs) const {
    const auto joint_shape =
        outputs[0].GetTensorTypeAndShapeInfo().GetShape();
    if (joint_shape != std::vector<int64_t>{1, kJoints})
        throw std::runtime_error("Invalid fight reference joint shape");
    Reference result;
    result.joint_pos = Eigen::Map<const VecXf>(
        outputs[0].GetTensorData<float>(), kJoints);
    result.joint_vel = Eigen::Map<const VecXf>(
        outputs[1].GetTensorData<float>(), kJoints);
    if (!result.joint_pos.allFinite() ||
        !result.joint_vel.allFinite()) {
        throw std::runtime_error("Invalid fight reference data");
    }
    return result;
}

VecXf MimicControlFightModePolicyRunner::ToRobot(
    const VecXf& policy) const {
    VecXf robot(kJoints);
    for (int i = 0; i < kJoints; ++i)
        robot(policy_to_robot_[i]) = policy(i);
    return robot;
}

void MimicControlFightModePolicyRunner::DisplayPolicyInfo() {
    std::cout << policy_name_ << " policy: "
              << policy_path_.string() << "\n"
              << "Fight ONNX: " << kObs << " observations, "
              << kJoints << " actions, " << references_.size()
              << " frames at 50 Hz ("
              << references_.size() * 0.02 << " s)\n"
              << "Fight kp (SDK order): "
              << JointKp().transpose() << "\n"
              << "Fight kd (SDK order): "
              << JointKd().transpose() << "\n";
}

void MimicControlFightModePolicyRunner::OnEnter() {
    frame_ = 0;
    holding_last_frame_ = false;
    run_cnt_ = 0;
    previous_action_ = VecXf::Zero(kJoints);
    observation_.setZero();
}

void MimicControlFightModePolicyRunner::ValidateObservation(
    const RobotBasicState& robot) const {
    if (robot.joint_pos.size() != kJoints ||
        robot.joint_vel.size() != kJoints ||
        !robot.joint_pos.allFinite() ||
        !robot.joint_vel.allFinite() ||
        !robot.base_rot_mat.allFinite() ||
        !robot.base_omega.allFinite()) {
        throw std::runtime_error(
            "Invalid fight robot observation");
    }
}

void MimicControlFightModePolicyRunner::FillObservation(
    const RobotBasicState& robot, const Reference& reference) {
    observation_.setZero();
    observation_.segment(0, kJoints) = reference.joint_pos;
    observation_.segment(kJoints, kJoints) = reference.joint_vel;
    const int gravity_offset = 2 * kJoints;
    observation_.segment<3>(gravity_offset) =
        robot.base_rot_mat.transpose() * Vec3f(0.0f, 0.0f, -1.0f);
    const int angular_velocity_offset = gravity_offset + 3;
    observation_.segment<3>(angular_velocity_offset) = robot.base_omega;
    const int joint_offset = angular_velocity_offset + 3;
    for (int i = 0; i < kJoints; ++i) {
        observation_(joint_offset + i) =
            robot.joint_pos(policy_to_robot_[i]) - default_(i);
        observation_(joint_offset + kJoints + i) =
            robot.joint_vel(policy_to_robot_[i]);
    }
    observation_.tail(kJoints) = previous_action_;
}

RobotAction MimicControlFightModePolicyRunner::BuildRobotAction(
    const VecXf& action) const {
    RobotAction result;
    result.goal_joint_pos =
        ToRobot(default_ + scale_.cwiseProduct(action));
    result.goal_joint_vel = VecXf::Zero(kJoints);
    result.tau_ff = VecXf::Zero(kJoints);
    result.kp = JointKp();
    result.kd = JointKd();
    if (!result.goal_joint_pos.allFinite())
        throw std::runtime_error("Non-finite fight joint target");
    return result;
}

RobotAction MimicControlFightModePolicyRunner::GetRobotAction(
    const RobotBasicState& robot, const UserCommand&) {
    ValidateObservation(robot);
    const auto& reference = references_.at(frame_);
    FillObservation(robot, reference);
    const char* outputs[] = {"actions"};
    auto values = Infer(observation_, frame_, outputs, 1);
    const auto shape =
        values[0].GetTensorTypeAndShapeInfo().GetShape();
    if (shape != std::vector<int64_t>{1, kJoints})
        throw std::runtime_error("Invalid fight action shape");
    VecXf action = Eigen::Map<const VecXf>(
        values[0].GetTensorData<float>(), kJoints);
    if (!action.allFinite())
        throw std::runtime_error("Non-finite fight action");
    RobotAction result = BuildRobotAction(action);
    previous_action_ = action;
    ++run_cnt_;
    if (frame_ + 1 < static_cast<int>(references_.size())) {
        ++frame_;
    } else {
        holding_last_frame_ = true;
    }
    return result;
}
