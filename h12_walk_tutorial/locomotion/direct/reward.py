import torch

# Math
from isaaclab.utils.math import quat_apply_inverse, yaw_quat

# Penalty
def lin_vel_z_l2_penalty(robot):
    root_lin_vel_bz = robot.data.root_lin_vel_b[:,2]
    return torch.square(root_lin_vel_bz)

def ang_vel_xy_l2_penalty(robot):
    root_ang_vel_b_xy = robot.data.root_ang_vel_b[:,:2]
    return torch.sum(torch.square(root_ang_vel_b_xy), dim = -1)

def dof_acc_l2_penalty(robot):
    joint_acc = robot.data.joint_acc
    return torch.sum(torch.square(joint_acc), dim = 1)

def action_rate_l2_penalty(action, last_action):
    return torch.sum(torch.square(action-last_action), dim=-1)

def termination_penalty(termination):
    return termination.float()

def joint_limit_penalty(robot, joint_names_expr = None):
    joint_names = []
    if joint_names_expr is not None:
        for joint_dummy in joint_names_expr:
            for joint_name in joint_dummy:
                joint_names.append(joint_name)
        
        joint_idx, _ = robot.find_joints(joint_names)

        out_of_limits = -(robot.data.joint_pos[:, joint_idx] - robot.data.soft_joint_pos_limits[:, joint_idx, 0]).clip(max = 0.0)
        out_of_limits += (robot.data.joint_pos[:, joint_idx] - robot.data.soft_joint_pos_limits[:, joint_idx, 1]).clip(min = 0.0)
    
    else:
        out_of_limits = -(robot.data.joint_pos[:, :] - robot.data.soft_joint_pos_limits[:, :, 0]).clip(max = 0.0)
        out_of_limits += (robot.data.joint_pos[:, :] - robot.data.soft_joint_pos_limits[:, :, 1]).clip(min = 0.0)
    
    return torch.sum(out_of_limits, dim = -1)

def feet_gait_reward(episode_length_buf, step_dt, period, offset, contact_sensor, contact_idx, command, threshold = 0.5):
    
    is_contact = contact_sensor.data.current_contact_time[:, contact_idx] > 0
    global_phase = ((episode_length_buf * step_dt) % period / period).unsqueeze(1)
    phases = []

    for offset_ in offset:
        phase = (global_phase + offset_) % 1.0
        phases.append(phase)
    leg_phase = torch.cat(phases, dim=-1)

    reward = torch.zeros(episode_length_buf.shape[0], dtype=torch.float, device=episode_length_buf.device)
    for i in range(len(contact_idx)):
        is_stance = leg_phase[:, i] < threshold
        reward += ~(is_stance ^ is_contact[:, i])

    if command is not None:
        cmd_norm = torch.norm(command, dim=1)
        reward *= cmd_norm > 0.1
    return reward

def track_lin_vel_xy_xy_exp_reward(robot, command, std):
    vel_yaw = quat_apply_inverse(yaw_quat(robot.data.root_quat_w), robot.data.root_lin_vel_w[:,:3])
    lin_vel_error = torch.sum(
        torch.square(command[:,:2] - vel_yaw[:,:2]), dim = -1
    )

    return torch.exp(-lin_vel_error/std**2)

def track_ang_vel_z_world_exp(robot, command, std):
    ang_vel_error = torch.square(command[:,2] - robot.data.root_ang_vel_w[:,2])
    return torch.exp(-ang_vel_error/std**2)

def foot_clearance_reward(robot, feet_idx, target_height, std, tanh_mult):
    foot_z_target_error = torch.square(robot.data.body_pos_w[:,feet_idx,2] - target_height)
    foot_velocity_tanh = torch.tanh(tanh_mult * torch.norm(robot.data.body_lin_vel_w[:, feet_idx, :2], dim=2))
    reward = foot_z_target_error * foot_velocity_tanh
    return torch.exp(-torch.sum(reward, dim=1) / std)