// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include "FSMState.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "isaaclab/envs/mdp/terminations.h"
#include "DataLogger.h"
#include <algorithm>
#include <chrono>
#include <vector>

class State_RLBase : public FSMState
{
public:
    State_RLBase(int state_mode, std::string state_string);
    
    void enter()
    {
        if (!env) {
            spdlog::warn("State_RLBase::enter: Environment is null. Skipping initialization.");
            return;
        }

        env->robot->update();
        const auto joint_count = env->robot->data.joint_stiffness.size();
        transition_entry_q.resize(joint_count);
        transition_entry_kp.resize(joint_count);
        transition_entry_kd.resize(joint_count);

        // Preserve the previous state's measured pose and gains. run() blends
        // these values into the learned controller instead of switching both
        // targets and closed-loop stiffness in one frame.
        for (int i = 0; i < env->robot->data.joint_stiffness.size(); ++i)
        {
            transition_entry_q[i] = lowstate->msg_.motor_state()[i].q();
            transition_entry_kp[i] = lowcmd->msg_.motor_cmd()[i].kp();
            transition_entry_kd[i] = lowcmd->msg_.motor_cmd()[i].kd();
            if (transition_duration_s <= 0.0) {
                lowcmd->msg_.motor_cmd()[i].kp() = env->robot->data.joint_stiffness[i];
                lowcmd->msg_.motor_cmd()[i].kd() = env->robot->data.joint_damping[i];
            }
            lowcmd->msg_.motor_cmd()[i].dq() = 0;
            lowcmd->msg_.motor_cmd()[i].tau() = 0;
        }
        transition_start_time = std::chrono::steady_clock::now();
        // Start policy thread
        policy_thread_running = true;
        policy_thread = std::thread([this]{
            using clock = std::chrono::high_resolution_clock;
            const std::chrono::duration<double> desiredDuration(env->step_dt);
            const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);

            // Initialize timing
            auto sleepTill = clock::now() + dt;
            env->reset();

            while (policy_thread_running)
            {
                env->step();

                // Sleep
                std::this_thread::sleep_until(sleepTill);
                sleepTill += dt;
            }
        });
    }

    void run();
    
    void exit()
    {
        policy_thread_running = false;
        if (policy_thread.joinable()) {
            policy_thread.join();
        }
    }

private:
    std::string policy_name;
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;
    std::unique_ptr<DataLogger> logger;
    bool enable_logging = false;
    std::chrono::duration<double> logging_dt{0.02};
    std::chrono::steady_clock::time_point last_log_time;
    std::chrono::steady_clock::time_point start_time;
    double transition_duration_s = 0.5;
    std::chrono::steady_clock::time_point transition_start_time;
    std::vector<float> transition_entry_q;
    std::vector<float> transition_entry_kp;
    std::vector<float> transition_entry_kd;

    std::thread policy_thread;
    bool policy_thread_running = false;
};

REGISTER_FSM(State_RLBase)
