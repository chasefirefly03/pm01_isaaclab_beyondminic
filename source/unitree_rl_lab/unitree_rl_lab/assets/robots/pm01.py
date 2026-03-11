# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Configuration for Unitree robots.

Reference: https://github.com/unitreerobotics/unitree_ros
"""

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import IdealPDActuatorCfg, ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.utils import configclass



@configclass
class UnitreeArticulationCfg(ArticulationCfg):
    """Configuration for Unitree articulations."""

    joint_sdk_names: list[str] = None

    soft_joint_pos_limit_factor = 0.9


@configclass
class UnitreeUsdFileCfg(sim_utils.UsdFileCfg):
    activate_contact_sensors: bool = True
    rigid_props = sim_utils.RigidBodyPropertiesCfg(
        disable_gravity=False,
        retain_accelerations=False,
        linear_damping=0.0,
        angular_damping=0.0,
        max_linear_velocity=1000.0,
        max_angular_velocity=1000.0,
        max_depenetration_velocity=1.0,
    )
    articulation_props = sim_utils.ArticulationRootPropertiesCfg(
        enabled_self_collisions=True, solver_position_iteration_count=8, solver_velocity_iteration_count=4
    )


ARMATURE_1 = 0.045325
ARMATURE_2 = 0.039175

NATURAL_FREQ = 10 * 2.0 * 3.1415926535  # 10Hz
DAMPING_RATIO = 2.0

# STIFFNESS_1 = ARMATURE_1 * NATURAL_FREQ**2  # 178.936
# STIFFNESS_2 = ARMATURE_2 * NATURAL_FREQ**2  # 154.657
STIFFNESS_1 = 120
STIFFNESS_2 = 50

# DAMPING_1 = 2.0 * DAMPING_RATIO * ARMATURE_1 * NATURAL_FREQ # 11.391
# DAMPING_2 = 2.0 * DAMPING_RATIO * ARMATURE_2 * NATURAL_FREQ # 9.849
DAMPING_1 = 10.0
DAMPING_2 = 5.0


PM01_CFG = UnitreeArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path="/home/ubuntu/workspace/unitree_rl_lab/source/unitree_rl_lab/unitree_rl_lab/assets/robots/pm01_usd/pm01.usd",
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, solver_position_iteration_count=4, solver_velocity_iteration_count=4
            # enabled_self_collisions=True, solver_position_iteration_count=4, solver_velocity_iteration_count=4
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.8),    #0.8
        joint_pos={
            "j00_hip_pitch_l": -0.24,
            "j01_hip_roll_l": 0.0,
            "j02_hip_yaw_l": 0.0,
            "j03_knee_pitch_l": 0.48,
            "j04_ankle_pitch_l": -0.24,
            "j05_ankle_roll_l": 0.0,
            "j06_hip_pitch_r": -0.24,
            "j07_hip_roll_r": 0.0,
            "j08_hip_yaw_r": 0.0,
            "j09_knee_pitch_r": 0.48,
            "j10_ankle_pitch_r": -0.24,
            "j11_ankle_roll_r": 0.0,

            # 腰部 (1个关节)
            "j12_waist_yaw": 0.0,

            # 左臂 (5个关节)
            "j13_shoulder_pitch_l": 0.2, #0
            "j14_shoulder_roll_l": 0.13, #0.1
            "j15_shoulder_yaw_l": 0.0,
            "j16_elbow_pitch_l": -0.65, #0.0
            "j17_elbow_yaw_l": 0.0,

            # 右臂 (5个关节)
            "j18_shoulder_pitch_r": 0.2, #0
            "j19_shoulder_roll_r": -0.13, #0.1
            "j20_shoulder_yaw_r": 0.0,
            "j21_elbow_pitch_r": -0.65, #0.0
            "j22_elbow_yaw_r": 0.0,

            # 头部 (1个关节)
            "j23_head_yaw": 0.0,
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=1.0,
    actuators={
        "legs":ImplicitActuatorCfg(
            joint_names_expr = [
                # 左腿 (6个关节)
                "j00_hip_pitch_l", "j01_hip_roll_l", "j02_hip_yaw_l", 
                "j03_knee_pitch_l", "j04_ankle_pitch_l", "j05_ankle_roll_l",
                
                # 右腿 (6个关节)
                "j06_hip_pitch_r", "j07_hip_roll_r", "j08_hip_yaw_r", 
                "j09_knee_pitch_r", "j10_ankle_pitch_r", "j11_ankle_roll_r",

                # 腰部 (1个关节)
                "j12_waist_yaw",
                
                # 左臂 (5个关节)
                "j13_shoulder_pitch_l", "j14_shoulder_roll_l", "j15_shoulder_yaw_l",
                "j16_elbow_pitch_l", "j17_elbow_yaw_l",
                
                # 右臂 (5个关节)
                "j18_shoulder_pitch_r", "j19_shoulder_roll_r", "j20_shoulder_yaw_r",
                "j21_elbow_pitch_r", "j22_elbow_yaw_r",
                
                # 头部 (1个关节)
                "j23_head_yaw"
            ],
            effort_limit={
                ".*_hip_pitch_.*": 164,
                ".*_hip_roll_.*": 164,
                ".*_hip_yaw_.*": 52,
                ".*_knee_pitch_.*": 164,
                ".*_ankle_pitch_.*": 52,
                ".*_ankle_roll_.*": 52,
                "j12_waist_yaw": 52,
                ".*_shoulder_.*": 52,
                ".*_elbow_.*": 52,
                "j23_head_yaw": 52,
            },

            velocity_limit={
                ".*_hip_pitch_.*": 26.3,
                ".*_hip_roll_.*": 26.3,
                ".*_hip_yaw_.*": 35.2,
                ".*_knee_pitch_.*": 26.3,
                ".*_ankle_pitch_.*": 35.2,
                ".*_ankle_roll_.*": 35.2,
                "j12_waist_yaw": 35.2,
                ".*_shoulder_.*": 35.2,
                ".*_elbow_.*": 35.2,
                "j23_head_yaw": 35.2,
            },

            stiffness={
                ".*_hip_pitch_.*": STIFFNESS_1,  
                ".*_hip_roll_.*":  STIFFNESS_1,  
                ".*_knee_.*":      STIFFNESS_1,    
                ".*_hip_yaw_.*":   STIFFNESS_2,
                ".*_ankle_.*":     STIFFNESS_2,
                ".*_waist_.*":     STIFFNESS_2,
                ".*_shoulder_.*":  STIFFNESS_2,
                ".*_elbow_.*":     STIFFNESS_2,
                ".*_head_.*":      STIFFNESS_2,
            },       

            damping={
                ".*_hip_pitch_.*": DAMPING_1,  
                ".*_hip_roll_.*":  DAMPING_1,  
                ".*_knee_.*":      DAMPING_1,    
                ".*_hip_yaw_.*":   DAMPING_2, 
                ".*_ankle_.*":     DAMPING_2,
                ".*_waist_.*":     DAMPING_2,
                ".*_shoulder_.*":  DAMPING_2,
                ".*_elbow_.*":     DAMPING_2,
                ".*_head_.*":      DAMPING_2, 
            },  
            armature = {
            ".*_hip_pitch_.*": ARMATURE_1,
            ".*_hip_roll_.*":  ARMATURE_1,
            ".*_knee_.*":      ARMATURE_1,
            ".*_hip_yaw_.*":   ARMATURE_2,
            ".*_ankle_.*":     ARMATURE_2,
            ".*_waist_.*":     ARMATURE_2,
            ".*_shoulder_.*":  ARMATURE_2,
            ".*_elbow_.*":     ARMATURE_2,
            ".*_head_.*":      ARMATURE_2,
        },         
        ),

    },
    joint_sdk_names=[
        "j00_hip_pitch_l", 
        "j01_hip_roll_l", 
        "j02_hip_yaw_l", 
        "j03_knee_pitch_l",
        "j04_ankle_pitch_l",
        "j05_ankle_roll_l",
        "j06_hip_pitch_r", 
        "j07_hip_roll_r", 
        "j08_hip_yaw_r", 
        "j09_knee_pitch_r", 
        "j10_ankle_pitch_r", 
        "j11_ankle_roll_r",
        "j12_waist_yaw",
        "j13_shoulder_pitch_l", 
        "j14_shoulder_roll_l", 
        "j15_shoulder_yaw_l",
        "j16_elbow_pitch_l", 
        "j17_elbow_yaw_l",
        "j18_shoulder_pitch_r", 
        "j19_shoulder_roll_r", 
        "j20_shoulder_yaw_r",
        "j21_elbow_pitch_r", 
        "j22_elbow_yaw_r",
        "j23_head_yaw"
    ],
           
)


# PM01_MIMIC_ACTION_SCALE = {}
# for a in PM01_CFG.actuators.values():
#     e = a.effort_limit_sim
#     s = a.stiffness
#     names = a.joint_names_expr
#     if not isinstance(e, dict):
#         e = {n: e for n in names}
#     if not isinstance(s, dict):
#         s = {n: s for n in names}
#     for n in names:
#         if n in e and n in s and s[n]:
#             PM01_MIMIC_ACTION_SCALE[n] = 0.25 * e[n] / s[n]
