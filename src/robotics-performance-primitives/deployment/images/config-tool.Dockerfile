# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

FROM python:3.12-slim-bookworm@sha256:6a0e06f5ba0b373d051aabd3fffb9b873f27f9a2a3a14bcbe37dee6f0e3bbc70

WORKDIR /opt/rpp
COPY requirements.txt /opt/rpp/requirements.txt
RUN python -m pip install --no-cache-dir --only-binary=:all: --retries 0 --timeout 30 \
    --disable-pip-version-check -r /opt/rpp/requirements.txt
COPY __init__.py /opt/rpp/deployment/__init__.py
COPY render/__init__.py /opt/rpp/deployment/render/__init__.py
COPY render/camera_config.py /opt/rpp/deployment/render/camera_config.py
COPY schema /opt/rpp/deployment/schema
ENV PYTHONDONTWRITEBYTECODE=1
USER 1000:1000
ENTRYPOINT ["python", "-m", "deployment.render.camera_config"]
