"""RT robot CPG residual locomotion task."""

import gymnasium as gym

from . import agents

gym.register(
    id="RtRobot-CpgResidual-Direct-v0",
    entry_point=f"{__name__}.rt_robot_env:RtRobotCpgResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.rt_robot_env_cfg:RtRobotCpgResidualEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:RtRobotPPORunnerCfg",
    },
)

