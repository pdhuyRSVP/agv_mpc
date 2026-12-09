#!/usr/bin/env python3

"""Load a frozen Adaptive Q-R SAC actor for deployment."""

from pathlib import Path

import torch

from rl_mpc_runtime.agents.sac_networks import (
    ACTION_DIM,
    HIDDEN_SIZES,
    OBS_DIM,
    SquashedGaussianActor
)


POLICY_FORMAT = 'sac_mpc_actor_v2'

MPC_PARAMETER_ORDER = [
    'alpha_Qxy',
    'alpha_Qyaw',
    'alpha_Rv',
    'alpha_Rw',
    'v_ref'
]


def build_actor(state_dict):

    actor = SquashedGaussianActor(
        obs_dim=OBS_DIM,
        action_dim=ACTION_DIM,
        hidden_sizes=HIDDEN_SIZES
    ).cpu()

    actor.load_state_dict(
        state_dict,
        strict=True
    )

    actor.eval()

    actor.requires_grad_(False)

    return actor


def load_exported_actor(policy_path):

    policy_path = Path(
        policy_path
    ).expanduser()

    if not policy_path.is_file():

        raise FileNotFoundError(
            f'Policy not found: {policy_path}'
        )

    payload = torch.load(
        policy_path,
        map_location='cpu',
        weights_only=True
    )

    # ----------------------------------------------------
    # 1. Validate policy format
    # ----------------------------------------------------

    if (
        not isinstance(payload, dict)
        or payload.get('format') != POLICY_FORMAT
    ):

        raise ValueError(
            'Unsupported actor policy format'
        )

    # ----------------------------------------------------
    # 2. Validate network architecture
    # ----------------------------------------------------

    if payload.get('observation_dim') != OBS_DIM:

        raise ValueError(
            'Policy observation dimension mismatch'
        )

    if payload.get('action_dim') != ACTION_DIM:

        raise ValueError(
            'Policy action dimension mismatch'
        )

    if (
        tuple(payload.get('hidden_sizes', ()))
        != HIDDEN_SIZES
    ):

        raise ValueError(
            'Policy actor architecture mismatch'
        )

    # ----------------------------------------------------
    # 3. Validate action semantics
    # ----------------------------------------------------

    if (
        payload.get('action_semantics')
        != 'sac_command_before_adapter'
    ):

        raise ValueError(
            'Policy action semantics mismatch'
        )

    # ----------------------------------------------------
    # 4. Validate Adaptive Q-R metadata
    # ----------------------------------------------------

    metadata = payload.get('metadata')

    if not isinstance(metadata, dict):

        raise ValueError(
            'Missing policy metadata'
        )

    if metadata.get('checkpoint_version') != 2:

        raise ValueError(
            'Unsupported checkpoint version'
        )

    if metadata.get('mpc_adaptation') != 'Q_R_v_ref':

        raise ValueError(
            'Policy is not an Adaptive Q-R policy'
        )

    if (
        metadata.get('mpc_parameter_order')
        != MPC_PARAMETER_ORDER
    ):

        raise ValueError(
            'MPC parameter order mismatch'
        )

    # ----------------------------------------------------
    # 5. Load frozen actor
    # ----------------------------------------------------

    actor = build_actor(
        payload['actor_state_dict']
    )

    return actor, metadata