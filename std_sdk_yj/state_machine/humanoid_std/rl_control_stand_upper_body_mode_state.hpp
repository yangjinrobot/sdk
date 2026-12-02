#pragma once

#include "state_base.h"
#include "rl_control_stand_upper_body_mode_policy_runner.hpp"

#include <chrono>

namespace humanoid_std {

class RLControlStandUpperBodyModeState final : public StateBase {
    std::shared_ptr<RLControlStandUpperBodyModePolicyRunner> policy_;
    RobotBasicState robot_{};
    MatXf command_;
    RobotMotionState mode_;
    int ticks_ = 0;
    bool failed_ = false;

    static bool IsAllowedSource(uint32_t source) {
        return source == RobotMotionState::AmpControl_NiRenWalk_Mode;
    }

    static StateName ReturnState(uint32_t mode) {
        switch (mode) {
            case RobotMotionState::AmpControl_NiRenWalk_Mode:
                return StateName::kAmpControlNiRenWalkMode;
            default:
                return StateName::kInvalid;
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
                "Invalid RL stand upper-body feedback");
        }
    }

    void Fail(const std::exception& error) {
        failed_ = true;
        std::cerr << "[RL_CONTROL_STAND_UPPER_BODY] "
                  << error.what() << "; entering damping\n";
    }

public:
    RLControlStandUpperBodyModeState(
        const RobotName& robot, const std::string& name,
        std::shared_ptr<ControllerData> data,
        RLControlStandUpperBodyModePolicyRunner::Gesture gesture,
        RobotMotionState mode)
        : StateBase(robot, name, data),
          mode_(mode),
          policy_(
              std::make_shared<
                  RLControlStandUpperBodyModePolicyRunner>(
                  gesture, robot)) {
        if (robot != RobotName::CR1STANDARD ||
            cp_ptr_->dof_num_ != 21) {
            throw std::invalid_argument(
                "RL Stand upper-body gesture requires "
                "CR1STANDARD / 21 DOF");
        }
        policy_->DisplayPolicyInfo();
    }

    void OnEnter() override {
        const uint32_t source = msfb_.GetCurrentState();
        if (!IsAllowedSource(source)) {
            failed_ = true;
            std::cerr << "[RL_CONTROL_STAND_UPPER_BODY] "
                      << "entry requires upright control; "
                      << "entering damping\n";
            return;
        }
        msfb_.UpdateCurrentState(mode_);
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
            std::cout << "[RL_CONTROL_STAND_UPPER_BODY] mode=0x"
                      << std::hex << static_cast<uint32_t>(mode_)
                      << std::dec
                      << "; Stand lower body, arm plan 3.0 s\n";
        } catch (const std::exception& error) {
            Fail(error);
        }
    }

    void OnExit() override {
        policy_->OnExit();
        msfb_.UpdateCurrentGait(0);
    }

    void Run() override {
        if (LoseControlJudge() ||
            uc_ptr_->GetUserCommand()->target_mode ==
                RobotMotionState::ZeroPos) {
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
                        "RL Stand upper-body inference "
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
        const uint32_t target =
            uc_ptr_->GetUserCommand()->target_mode;
        if (target == RobotMotionState::ZeroPos) {
            return StateName::kZeroPos;
        }
        const StateName return_state = ReturnState(target);
        if (return_state == StateName::kInvalid) {
            policy_->CancelArmLowering();
            return static_cast<StateName>(mode_);
        }
        policy_->RequestArmLowering();
        if (policy_->IsArmLoweringComplete() && ticks_ == 0) {
            return return_state;
        }
        return static_cast<StateName>(mode_);
    }
};

}  // namespace humanoid_std
