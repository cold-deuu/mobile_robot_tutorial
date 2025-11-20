# Copyright (c) 2022-2025, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import math
from dataclasses import MISSING

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg, RayCasterCfg, patterns
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR, ISAACLAB_NUCLEUS_DIR
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

##
# Pre-defined configs
##
from isaaclab.terrains.config.rough import ROUGH_TERRAINS_CFG  # isort: skip

# Robot
from isaaclab_assets.robots.unitree import H1_MINIMAL_CFG

# MDP
from isaaclab.envs.mdp.commands.commands_cfg import UniformVelocityCommand, UniformVelocityCommandCfg
from isaaclab.envs.mdp.actions.actions_cfg import JointActionCfg, JointPositionActionCfg
from isaaclab.envs.mdp import base_lin_vel, base_ang_vel, generated_commands, joint_pos_rel, joint_vel_rel, last_action, height_scan, projected_gravity, joint_effort
from isaaclab.envs.mdp import randomize_rigid_body_material, randomize_rigid_body_mass, randomize_rigid_body_com
from isaaclab.envs.mdp import apply_external_force_torque, reset_root_state_uniform, reset_joints_by_scale, push_by_setting_velocity
from isaaclab.envs.mdp import track_lin_vel_xy_exp, track_ang_vel_z_exp
from isaaclab.envs.mdp import lin_vel_z_l2, ang_vel_xy_l2, joint_torques_l2, joint_acc_l2, action_rate_l2
from isaaclab.envs.mdp import is_terminated, joint_pos_limits, joint_deviation_l1
from isaaclab.envs.mdp import undesired_contacts, illegal_contact, flat_orientation_l2, joint_pos_limits
from isaaclab.envs.mdp import time_out, root_height_below_minimum, base_height_l2

# Custom Rewards
from locomotion.mdp.rewards import feet_air_time, track_lin_vel_xy_yaw_frame_exp, feet_slide, feet_air_time_positive_biped, track_ang_vel_z_world_exp, foot_clearance_reward, feet_gait, foot_swing_height_reward
from locomotion.robot.h12_config import H12_CFG, H1_CFG

# Custom Observation
from locomotion.mdp.observation import gait_phase

##
# Scene definition
##



# Manager Base Env : Scene Cfg, Command Cfg, Action Cfg 등등을 나눠서 매니저 기반으로 동작
# 각각의 매니저는 액션을 가하거나, 리워드를 계산하거나 등등의 역할을 수행함
@configclass
class SceneCfg(InteractiveSceneCfg):
    """
    Environment 의 Scene 을 구성하는 단계
    """

    # ground : 보행에서 Ground 는 지형을 나누어 구성할 수 있음
    terrain = TerrainImporterCfg(
        prim_path = "/World/ground",
        terrain_type = "plane", # generator
        # or
        # terrain_type = "generator",
        # terrain_generator = ROUGH_TERRAINS_CFG, 
        # max_init_terrain_level=5, # 지형의 레벨을 정의, Curriculum Learning 을 위한 Config, Flat 에서는 필요 없음
        collision_group = -1, # 지형은 다른 모든 로봇과는 충돌해야함, 단 자기 자신은 Static 한 물체. -1 은 정적 + 모든 로봇과 충돌 상태, 양수인 같은 그룹끼리는 충돌
        physics_material = sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0
        ),
        # 지형이 어떻게 보일지? 아래는 대리석처럼 보이게 끔
        # 정의하는 것이 좋은 경우 (비전 중심):

        # 시뮬레이션에서 카메라 센서를 사용할 때

        # 로봇이 카메라 이미지(RGB)를 입력으로 받아 지형을 인식해야 하는 경우 (예: 비전 기반 보행)

        # 시뮬레이션 결과를 시각적으로 확인하거나 데모 영상을 만들어야 할 때
        # visual_material=sim_utils.MdlFileCfg(
        #     mdl_path=f"{ISAACLAB_NUCLEUS_DIR}/Materials/TilesMarbleSpiderWhiteBrickBondHoned/TilesMarbleSpiderWhiteBrickBondHoned.mdl",
        #     project_uvw=True,
        #     texture_scale=(0.25, 0.25),
        # ),
        debug_vis = False, # 디버그용 Visualize 툴
    )

    robot : ArticulationCfg = H12_CFG.replace(prim_path = "/World/envs/env_.*/Robot")
    
    # Sensor
    # RayCaster : 레이저 센서, Flat 에선 필요없음
    # height_scanner = RayCasterCfg(
    #     # 레이저 센서 부착 위치를 base 기준으로 부착
    #     prim_path="/World/envs/env_.*/Robot/base",
    #     # 단 Base 기준으로 z+=20.0 만큼
    #     offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 20.0)),
    #     # 이 센서는 로봇이 yaw 방향 기울어짐이 있을때는 그 기울어짐을 반영하지만
    #     # Pitch, roll 방향 기울어짐은 반영하지 않음
    #     # 땅을 스캔할때 수평방향으로 스캔한다는 뜻
    #     ray_alignment="yaw",
    #     # 레이저를 어떻게 쏠것이냐? 격자 패턴으로 1.6 BY 1.0 사이즈를 스캔하겠다
    #     # 이때 해상도는 0.1 이다
    #     pattern_cfg=patterns.GridPatternCfg(resolution=0.1, size=[1.6, 1.0]),
    #     debug_vis = False,
    #     # 레이저가 뭘 스캔하냐? --> Ground 를 스캔한다
    #     mesh_prim_path=["/World/ground"],
    # )

    # 접촉을 감지할 대상 : Env/Robot << 로봇의 모든 링크 접촉 감지
    # history_length : 접촉 버퍼< 이전 2 스텝 + 현재까지 총 3개의 버퍼 사용
    # track_air_time : Contact 가 되지않은 시간을 감지하겠다
    contact_forces=ContactSensorCfg(prim_path = "/World/envs/env_.*/Robot/.*", history_length=3, track_air_time=True, debug_vis = True)

    sky_light = AssetBaseCfg(
        prim_path="/World/skyLight",
        spawn=sim_utils.DomeLightCfg(
            intensity=750.0,
            color=(0.75, 0.75, 0.75),
        )
    )

@configclass
class CommandsCfg:
    """
    Command Specifications
    """

    # base_velocity = UniformVelocityCommandCfg(
    #     asset_name="robot", # Scene_Cfg 에 robot 이라는 객체 생성 -> dict key 로 robot
    #     resampling_time_range = (10.0, 10.0), # 최대 10초, 최소 10초마다 샘플링, 즉 10초마다 새로운 Command 샘플링하도록
    #     rel_standing_envs = 0.02, # 정지 명령을 받을 환경의 상대적 비율
    #     rel_heading_envs = 1.0, # 각도 관련해서는 각속도 명령을 주는게 아니라 Heading Angle 명령을 주는 Percent
    #     heading_command = True, # rel_heading_env>0 이고 이 명령이 True 면 Rotation 관련해서는 절대각도를 준다
    #     heading_control_stiffness=0.5, # Kp Gain of heading angle, 이걸로 목표 ang_vel_z 값 계산
    #     debug_vis=True,
    #     ranges = UniformVelocityCommandCfg.Ranges(
    #         lin_vel_x = (-1.0, 1.0),
    #         lin_vel_y = (-1.0, 1.0),
    #         ang_vel_z = (-1.0, 1.0), # rel_heading_env = 1.0 (100%) 이므로 사실상 이 값 무시
    #         heading   = (-math.pi, math.pi),
    #     ),

    # )


    base_velocity = UniformVelocityCommandCfg(
        asset_name="robot",
        resampling_time_range=(10.0, 10.0),
        rel_standing_envs=0.02,
        rel_heading_envs=1.0,
        heading_command=False,
        debug_vis=True,
        ranges=UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-0.3, 0.5), lin_vel_y=(-0.3, 0.3), ang_vel_z=(-0.5, 0.5)
        ),
    )



@configclass
class ActionCfg:
    """
    Action Specifications
    """

    joint_pos = JointPositionActionCfg(
        asset_name="robot",
        joint_names=[
            ".*_hip_yaw.*",
            ".*_hip_roll.*",
            ".*_hip_pitch.*",
            ".*_knee.*",
            # "torso.*",
    
            ".*_ankle.*"
        ],
        scale = 0.25, # Action Scale = 0.25 << Unitree Official
        use_default_offset=True # Default 자세에서 부터 delta 값만 학습 (init_state 에서인듯)
    )

    # 그러면 액션이 default_joint_pos + 0.5 * action 이런식으로 작용
    # Where Action = output of actor

@configclass
class ObservationCfg:

    @configclass
    class PolicyCfg(ObsGroup):
        """Observations for policy group."""

        # observation terms (order preserved)
        base_lin_vel = ObsTerm(func= base_lin_vel)
        base_ang_vel = ObsTerm(func= base_ang_vel, scale=0.2, noise=Unoise(n_min=-0.2, n_max=0.2))
        projected_gravity = ObsTerm(func= projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
        velocity_commands = ObsTerm(func= generated_commands, params={"command_name": "base_velocity"})
        joint_pos_rel = ObsTerm(func= joint_pos_rel, 
                                params = {
                                    "asset_cfg": SceneEntityCfg("robot",
                                                                joint_names=[
                                                                    ".*_hip_yaw.*",
                                                                    ".*_hip_roll.*",
                                                                    ".*_hip_pitch.*",
                                                                    ".*_knee.*",
                                                                    # "torso.*",
                                                            
                                                                    ".*_ankle.*"
                                                                ],)
                                },
                                noise=Unoise(n_min=-0.01, n_max=0.01))
        joint_vel_rel = ObsTerm(func= joint_vel_rel, 
                                params = {
                                    "asset_cfg": SceneEntityCfg("robot",
                                                                joint_names=[
                                                                    ".*_hip_yaw.*",
                                                                    ".*_hip_roll.*",
                                                                    ".*_hip_pitch.*",
                                                                    ".*_knee.*",
                                                                    # "torso.*",
                                                            
                                                                    ".*_ankle.*"
                                                                ],)
                                },
                                scale=0.05, noise=Unoise(n_min=-1.5, n_max=1.5))
        last_action = ObsTerm(func= last_action)
        gait_phase = ObsTerm(func= gait_phase, params={"period": 0.6})

        def __post_init__(self):
            # self.history_length = 5
            self.enable_corruption = True
            self.concatenate_terms = True

    # observation groups
    policy: PolicyCfg = PolicyCfg()

    # @configclass
    # class CriticCfg(ObsGroup):
    #     """Observations for critic group."""

    #     base_lin_vel = ObsTerm(func= base_lin_vel)
    #     base_ang_vel = ObsTerm(func= base_ang_vel, scale=0.2)
    #     projected_gravity = ObsTerm(func= projected_gravity)
    #     velocity_commands = ObsTerm(func= generated_commands, params={"command_name": "base_velocity"})
    #     joint_pos_rel = ObsTerm(func= joint_pos_rel)
    #     joint_vel_rel = ObsTerm(func= joint_vel_rel, scale=0.05)
    #     joint_effort = ObsTerm(func= joint_effort, scale=0.01)
    #     last_action = ObsTerm(func= last_action)
    #     gait_phase = ObsTerm(func= gait_phase, params={"period": 0.6})
    #     # height_scanner = ObsTerm(func=mdp.height_scan,
    #     #     params={"sensor_cfg": SceneEntityCfg("height_scanner")},
    #     #     clip=(-1.0, 5.0),
    #     # )

    #     # def __post_init__(self):
    #     #     self.history_length = 5

    # # privileged observations
    # critic: CriticCfg = CriticCfg()



@configclass
class EventCfg:
    """
    Configuration for events.
    
    Mode : startup, 에피소드 시작할때 처음 실행
    Mode : reset, 에피소드가 리셋될때 한번 실행
    Mode : interval, 에피소드가 진행되는 도중에 특정 시간 간격으로 실행
    """
    


    # startup
    physics_material = EventTerm(
        func=randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.8, 0.8),
            "dynamic_friction_range": (0.6, 0.6),
            "restitution_range": (0.0, 0.0),
            "num_buckets": 64,
        },
    )

    # randoimize_rigid_body_mass : 실제 로봇 배터리, 추가센서 등으로 무게가 차이가 날 수 있음
    # 이를 방지하기 위해서 base mass 에 최대 5kg 까지를 무작위로 더하거나 뺌
    # Operation : add 이용
    add_base_mass = EventTerm(
        func=randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            "mass_distribution_params": (-1.0, 3.0),
            "operation": "add",
        },
    )

    # randomize_rigid_body_com
    # base 의 무게중심을 무작위화
    # xy 로 최대 0.05m, z 로 최대 0.01m
    base_com = EventTerm(
        func=randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            "com_range": {"x": (-0.05, 0.05), "y": (-0.05, 0.05), "z": (-0.01, 0.01)},
        },
    )

    # reset
    # 리셋되자마자 실행할때 외력을 더하는 텀
    # 현재는 비활성화
    base_external_force_torque = EventTerm(
        func=apply_external_force_torque,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            "force_range": (0.0, 0.0),
            "torque_range": (-0.0, 0.0),
        },
    )

    # 리셋되자마자 root_state 의 상태를 설정
    # pose + velocity 를 해당 범위 안에서 무작위화
    reset_base = EventTerm(
        func=reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
            "velocity_range": {
                "x": (-0.5, 0.5),
                "y": (-0.5, 0.5),
                "z": (-0.5, 0.5),
                "roll": (-0.5, 0.5),
                "pitch": (-0.5, 0.5),
                "yaw": (-0.5, 0.5),
            },
        },
    )

    # 해당 범위 내에서 무작위 Joint Position 설정
    reset_robot_joints = EventTerm(
        func=reset_joints_by_scale,
        mode="reset",
        params={
            "position_range": (0.5, 1.5),
            "velocity_range": (0.0, 0.0),
        },
    )

    # interval
    # 보행중인 로봇을 밀어서 x,y 방향으로 해당 범위의 속도를 순간적으로 가해줌
    push_robot = EventTerm(
        func=push_by_setting_velocity,
        mode="interval",
        interval_range_s=(10.0, 15.0),
        params={"velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}},
    )

@configclass
class RewardsCfg:
    """Reward terms for the MDP."""

    lin_vel_z_l2 = RewTerm(func= lin_vel_z_l2, weight=-2.0)
    ang_vel_xy_l2 = RewTerm(func= ang_vel_xy_l2, weight=-0.05)
    dof_torques_l2 = RewTerm(func= joint_torques_l2, weight=-1.0e-7)
    dof_acc_l2 = RewTerm(func= joint_acc_l2, weight=-1.0e-7)
    action_rate_l2 = RewTerm(func= action_rate_l2, weight=-0.01)

    undesired_contacts = RewTerm(
        func= undesired_contacts,
        weight=-1.0,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=[".*hip.*", ".*knee.*"]), "threshold": 1.0},
    )

    # -- optional penalties
    flat_orientation_l2 = RewTerm(func= flat_orientation_l2, weight=-1.0)


    # H1 Reward
    termination_penalty = RewTerm(func=is_terminated, weight=-10.0)
    track_lin_vel_xy_exp = RewTerm(
        func=track_lin_vel_xy_yaw_frame_exp,
        weight=1.0,
        params={"command_name": "base_velocity", "std": 0.5},
    )
    track_ang_vel_z_exp = RewTerm(
        func=track_ang_vel_z_world_exp, weight=0.5, params={"command_name": "base_velocity", "std": 0.5}
    )
    feet_air_time = RewTerm(
        func=feet_air_time_positive_biped,
        weight=0.1,
        # weight=0.5,
        params={
            "command_name": "base_velocity",
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*ankle_roll.*"),
            "threshold": 0.4,
        },
    )
    feet_slide = RewTerm(
        func=feet_slide,
        weight=-0.1,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*ankle_roll.*"),
            "asset_cfg": SceneEntityCfg("robot", body_names=".*ankle_roll.*"),
        },
    )
    # Penalize ankle joint limits
    dof_pos_limits = RewTerm(
        func=joint_pos_limits, weight=-1.0, params={"asset_cfg": SceneEntityCfg("robot", joint_names=".*_ankle.*")}
    )
    # # Penalize deviation from default of the joints that are not essential for locomotion
    joint_deviation_hip = RewTerm(
        func=joint_deviation_l1,
        weight=-0.1,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_hip_yaw.*", ".*_hip_roll.*"])},
    )

    joint_deviation_arms = RewTerm(
        func=joint_deviation_l1,
        weight=-0.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=[".*_shoulder_.*", ".*_elbow.*"])},
    )
    joint_deviation_torso = RewTerm(
        func=joint_deviation_l1, weight=-0.0, params={"asset_cfg": SceneEntityCfg("robot", joint_names="torso.*")}
    )


    gait = RewTerm(
        func=feet_gait,
        weight=0.18,
        params={
            "period": 0.6,
            "offset": [0.0, 0.5],
            "threshold": 0.55,
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*ankle_roll.*"),
        },
    )

    feet_clearance = RewTerm(
        func= foot_clearance_reward,
        weight=10,
        params={
            "std": 0.05,
            "tanh_mult": 2.0,
            "target_height": 0.08,
            "asset_cfg": SceneEntityCfg("robot", body_names=".*ankle_roll.*"),
        },
    )



    # # -- robot
    base_height = RewTerm(func=base_height_l2, weight=-0.1, params={"target_height": 1.05})


@configclass
class TerminationsCfg:
    """Termination terms for the  """
    time_out = DoneTerm(func= time_out, time_out=True)
    base_contact = DoneTerm(
        func= illegal_contact,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="base"), "threshold": 0.8},
    )
    base_height = DoneTerm(func=root_height_below_minimum, params={"minimum_height": 0.3})


# @configclass
# class CurriculumCfg:
#     """Curriculum terms for the MDP."""

#     terrain_levels = CurrTerm(func=mdp.terrain_levels_vel)


##
# Environment configuration
##


@configclass
class H12LocomotionEnvCfg(ManagerBasedRLEnvCfg):
    """Configuration for the locomotion velocity-tracking environment."""

    # Scene settings
    scene: SceneCfg = SceneCfg(num_envs=4096, env_spacing=2.5)
    # Basic settings
    observations: ObservationCfg = ObservationCfg()
    actions: ActionCfg = ActionCfg()
    commands: CommandsCfg = CommandsCfg()
    # MDP settings
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    # curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        """Post initialization."""
        # general settings
        self.decimation = 4
        self.episode_length_s = 20.0
        # simulation settings
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        # update sensor update periods
        # we tick all the sensors based on the smallest update period (physics update period)
        # if self.scene.height_scanner is not None:
        #     self.scene.height_scanner.update_period = self.decimation * self.sim.dt
        if self.scene.contact_forces is not None:
            self.scene.contact_forces.update_period = self.sim.dt

        # check if terrain levels curriculum is enabled - if so, enable curriculum for terrain generator
        # this generates terrains with increasing difficulty and is useful for training
        if getattr(self.curriculum, "terrain_levels", None) is not None:
            if self.scene.terrain.terrain_generator is not None:
                self.scene.terrain.terrain_generator.curriculum = True
        else:
            if self.scene.terrain.terrain_generator is not None:
                self.scene.terrain.terrain_generator.curriculum = False
        
        
        # Easy RL
        # Randomization
        self.events.push_robot = None
        self.events.add_base_mass = None
        self.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
        self.events.base_external_force_torque.params["asset_cfg"].body_names = [".*torso_link"]
        self.events.reset_base.params = {
            "pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
            "velocity_range": {
                "x": (0.0, 0.0),
                "y": (0.0, 0.0),
                "z": (0.0, 0.0),
                "roll": (0.0, 0.0),
                "pitch": (0.0, 0.0),
                "yaw": (0.0, 0.0),
            },
        }
        self.events.base_com = None

        # Rewards
        # self.rewards.undesired_contacts = None
        # self.rewards.flat_orientation_l2.weight = -1.0
        # self.rewards.dof_torques_l2.weight = 0.0
        # self.rewards.action_rate_l2.weight = -0.005
        # self.rewards.dof_acc_l2.weight = -1.25e-7
        # self.rewards.feet_air_time = None
        # self.rewards.feet_air_time.params["threshold"] = 0.6

        # Commands
        self.commands.base_velocity.ranges.lin_vel_x = (0.0, 1.0)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (-1.0, 1.0)

        # Terminations
        self.terminations.base_contact.params["sensor_cfg"].body_names = ".*torso_link"
        # self.terminations.base_contact = None
        
        # self.terminations.base_contact.params["threshold"] = 0.01

