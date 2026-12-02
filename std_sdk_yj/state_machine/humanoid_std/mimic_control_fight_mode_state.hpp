#pragma once

#include "state_base.h"
#include "mimic_control_fight_mode_policy_runner.hpp"

#include <chrono>

namespace humanoid_std {

// Full-body boxing policy. It is entered from an upright locomotion state,
// plays the embedded 1180-frame clip once, and holds the final frame until the
// operator requests a safe upright state, zero position, or damping.
class MimicControlFightModeState final : public StateBase {
    std::shared_ptr<MimicControlFightModePolicyRunner> policy_;
    RobotBasicState robot_{};
    MatXf command_;
    int ticks_ = 0;
    bool failed_ = false;

    static bool IsAllowedSource(uint32_t source) {
        switch (source) {
            case RobotMotionState::AmpControl_NiRenWalk_Mode:
            case RobotMotionState::AmpControl_GunShootWalk_Mode:
            case RobotMotionState::AmpControl_Walk2Run_Mode:
            case RobotMotionState::RLControl_Stand_Mode:
            case RobotMotionState::MjlabControl_Walk2Run_Mode:
                return true;
            default:
                return false;
        }
    }

    void ReadObservation() {
        robot_.joint_pos = ri_ptr_->GetJointPosition();
        robot_.joint_vel = ri_ptr_->GetJointVelocity();
        robot_.base_rpy = ri_ptr_->GetImuRpy();
        robot_.base_rot_mat = RpyToRm(robot_.base_rpy);
        robot_.base_omega = ri_ptr_->GetImuOmega();
        if (robot_.joint_pos.size() != 21 ||
            robot_.joint_vel.size() != 21 ||
            !robot_.joint_pos.allFinite() ||
            !robot_.joint_vel.allFinite() ||
            !robot_.base_rot_mat.allFinite() ||
            !robot_.base_omega.allFinite()) {
            throw std::runtime_error(
                "Invalid mimic_control_fight_mode feedback");
        }
    }

    void Fail(const std::exception& error) {
        failed_ = true;
        std::cerr << "[MIMIC_CONTROL_FIGHT_MODE] "
                  << error.what() << "; entering damping\n";
    }

    StateName ResolveExitState(uint32_t target) const {
        switch (target) {
            case RobotMotionState::AmpControl_NiRenWalk_Mode:
                return StateName::kAmpControlNiRenWalkMode;
            case RobotMotionState::AmpControl_GunShootWalk_Mode:
                return StateName::kAmpControlGunShootWalkMode;
            case RobotMotionState::AmpControl_Walk2Run_Mode:
                return StateName::kAmpControlWalk2RunMode;
            case RobotMotionState::RLControl_Stand_Mode:
                return StateName::kRLControlStandMode;
            case RobotMotionState::MjlabControl_Walk2Run_Mode:
                return StateName::kMjlabControlWalk2RunMode;
            case RobotMotionState::SuspendedStand:
                return StateName::kSuspendedStand;
            case RobotMotionState::WaitingForStand:
                return StateName::kIdle;
            case RobotMotionState::ZeroPos:
                return StateName::kZeroPos;
            default:
                return StateName::kMimicControlFightMode;
        }
    }

public:
    MimicControlFightModeState(
        const RobotName& robot, const std::string& name,
        std::shared_ptr<ControllerData> data)
        : StateBase(robot, name, data) {
        if (robot != RobotName::CR1STANDARD ||
            cp_ptr_->dof_num_ != 21) {
            throw std::invalid_argument(
                "MimicControl_Fight_Mode requires CR1STANDARD / 21 DOF");
        }
        policy_ =
            std::make_shared<MimicControlFightModePolicyRunner>(robot);
        policy_->DisplayPolicyInfo();
    }

    void OnEnter() override {
        const uint32_t source = msfb_.GetCurrentState();
        if (!IsAllowedSource(source)) {
            failed_ = true;
            std::cerr << "[MIMIC_CONTROL_FIGHT_MODE] "
                      << "entry requires upright locomotion; "
                      << "entering damping\n";
            return;
        }
        msfb_.UpdateCurrentState(
            RobotMotionState::MimicControl_Fight_Mode);
        msfb_.UpdateCurrentGait(0);
        ticks_ = 0;
        failed_ = false;
        auto& user = *uc_ptr_->GetUserCommand();
        user.forward_vel_scale = 0.0f;
        user.side_vel_scale = 0.0f;
        user.turnning_vel_scale = 0.0f;
        policy_->OnEnter();
        try {
            ReadObservation();
            std::cout << "[MIMIC_CONTROL_FIGHT_MODE] Playing "
                      << policy_->FrameCount()
                      << " embedded ONNX frames at 50 Hz; "
                      << "hold final frame; select RL standing or "
                      << "locomotion to exit\n";
        } catch (const std::exception& error) {
            Fail(error);
        }
    }

    void OnExit() override {
        policy_->OnExit();
        msfb_.UpdateCurrentGait(0);
    }

    void Run() override {
        const auto target =
            uc_ptr_->GetUserCommand()->target_mode;
        if (LoseControlJudge() ||
            target == RobotMotionState::ZeroPos) {
            return;
        }
        try {
            ReadObservation();
            if (ticks_ == 0) {
                const auto start = std::chrono::steady_clock::now();
                command_ =
                    policy_->GetRobotAction(
                        robot_, *uc_ptr_->GetUserCommand())
                        .ConvertToMat();
#ifndef MOTION_MASTER_MUJOCO_LOCKSTEP
                const auto elapsed =
                    std::chrono::steady_clock::now() - start;
                if (elapsed > std::chrono::milliseconds(20)) {
                    throw std::runtime_error(
                        "MimicControl_Fight_Mode inference "
                        "exceeded 20 ms");
                }
#endif
            }
            ticks_ = (ticks_ + 1) % policy_->decimation_;
            ri_ptr_->SetJointCommand(command_);
        } catch (const std::exception& error) {
            Fail(error);
        }
    }

    bool LoseControlJudge() override {
        const auto& user = *uc_ptr_->GetUserCommand();
        return failed_ || user.safe_control_mode != 0 ||
               user.target_mode == RobotMotionState::JointDamping;
    }

    StateName GetNextStateName() override {
        if (LoseControlJudge()) {
            return StateName::kJointDamping;
        }
        return ResolveExitState(
            uc_ptr_->GetUserCommand()->target_mode);
    }
};

}  // namespace humanoid_std
