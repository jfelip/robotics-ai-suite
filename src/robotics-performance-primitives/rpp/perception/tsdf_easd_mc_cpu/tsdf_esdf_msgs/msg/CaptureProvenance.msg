# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Temporal and source identity for one complete capture.
uint64 provider_instance_id
string<=64 rig_id
uint64 capture_sequence
uint64 capture_sequence_epoch
builtin_interfaces/Time capture_stamp
builtin_interfaces/Time manifest_publish_stamp
builtin_interfaces/Time first_source_stamp
builtin_interfaces/Time last_source_stamp
uint64 tf_snapshot_sequence
uint64 joint_state_sequence
uint64 calibration_generation
string<=32 time_domain
bool mask_applied
uint64 robot_model_version
uint64 mask_configuration_version
builtin_interfaces/Time joint_state_stamp
builtin_interfaces/Time mask_generated_stamp
uint64 mask_sequence
