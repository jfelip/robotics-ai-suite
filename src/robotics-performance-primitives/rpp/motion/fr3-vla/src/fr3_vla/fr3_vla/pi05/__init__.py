# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Components of the Pi0.5 leader runtime (entry point: :mod:`fr3_vla.pi05_leader_runtime`).

- :mod:`.node`: the ROS node, composed of the mixins below
- :mod:`.observation`: camera decoding, observation snapshot and model input
- :mod:`.leader`: integration of policy actions into the leader joint target
- :mod:`.peg`: optional PEG velocity filter interfaces
- :mod:`.gripper`: direct control of the continuous gripper node
- :mod:`.controllers`: controller manager switching
- :mod:`.homing`: velocity-controller homing
- :mod:`.fci_recovery`: FCI error recovery through the ROS 2 CLI
- :mod:`.service_calls`: blocking service-call helpers
- :mod:`.tokenizer`: single-threaded, cached OpenVINO tokenizer
- :mod:`.inference`: model loading and the policy control loop
- :mod:`.run_state`: operator-visible run state
- :mod:`.operator_control`: run state machine and the mode services
- :mod:`.tui`: interactive operator console
"""
