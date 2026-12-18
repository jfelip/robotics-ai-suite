# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

# Immutable complete synchronized snapshot from Process 0.
uint32 schema_version
string<=128 pool_uuid
CaptureProvenance provenance
CameraCalibration[<=4] calibrations
CameraObservation[<=4] observations
