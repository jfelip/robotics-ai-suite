# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Semantic fusion: every scene object is detected, from several cameras, where it is."""

import time
from collections import Counter

import numpy as np
import pytest

from harness.perception import class_of, horizontal_distance, match_tracks

pytestmark = pytest.mark.live


def scene_objects(session, classes):
    """Base-frame positions of the scene bodies of the expected classes."""
    sample = session.sim.state()
    objects = {}
    for body in sample.links:
        if class_of(body) in classes:
            objects[body] = session.sim.in_base(session.sim.object_pose(body, sample=sample),
                                                sample)[0]
    return objects


def test_fused_tracks_match_the_scene(clean, evidence):
    session = clean
    limits = session.limits['semantic']
    classes = limits['expected_classes']
    objects = scene_objects(session, classes)
    evidence.check('scene bodies of each class', Counter(class_of(b) for b in objects)
                   == Counter(classes), sorted(objects), classes)

    start = time.monotonic()
    time.sleep(limits['stable_window_s'])
    window = [tracks for _, tracks in session.tracks.since(start)]
    evidence.at_least('track messages', len(window), 5)
    latest = window[-1] if window else []
    counts = Counter(t.class_name for t in latest)
    for name, expected in classes.items():
        evidence.check(f'{name} tracks', counts.get(name, 0) == expected, counts.get(name, 0),
                       expected)

    matched = match_tracks(latest, objects)
    cameras = set()
    for body, (track, distance) in sorted(matched.items()):
        evidence.at_most(f'{body} position error', distance, limits['position_tolerance_m'])
        if track is None:
            continue
        seen = [c for c, n in zip(track.camera_ids, track.camera_point_counts) if n > 0]
        cameras.update(seen)
        evidence.at_least(f'{body} cameras', len(seen), limits['min_cameras_per_object'],
                          details=seen)
        history = np.array([t.position for tracks in window for t in tracks
                            if t.track_id == track.track_id])
        evidence.check(f'{body} track kept its id', len(history) >= 0.8 * len(window),
                       len(history), f'>= 80 % of {len(window)} messages')
        if len(history) > 1:
            evidence.at_most(f'{body} position std', float(history.std(axis=0).max()),
                             limits['max_position_std_m'])
    poles = set(session.plans['cameras']['poles'])
    evidence.check('every pole camera contributes', poles <= cameras, sorted(cameras),
                   sorted(poles))
    reported = limits.get('reported_classes', {})
    if reported:
        others = scene_objects(session, reported)
        evidence.note('reported classes', {
            'tracks': {name: counts.get(name, 0) for name in reported},
            'expected': reported,
            'matched': {body: (None if track is None else track.track_id, distance)
                        for body, (track, distance) in match_tracks(latest, others).items()}})
    assert not evidence.failures, evidence.summary()


def test_a_moved_object_is_followed(clean, evidence):
    session = clean
    limits = session.limits['semantic']
    body = session.plans['semantic']['follow_object']
    world = session.sim.object_pose(body)
    target = world[0] + np.asarray(limits['follow_offset_m'])
    session.moved.append(body)
    session.sim.set_body_pose(body, target, world[1])
    goal = session.sim.in_base((target, world[1]))[0]

    def followed():
        tracks = session.tracks.latest() or []
        distances = [horizontal_distance(t.position, goal) for t in tracks
                     if t.class_name == class_of(body)]
        return min(distances) if distances and min(distances) <= \
            limits['position_tolerance_m'] else None

    start = time.monotonic()
    distance = session.ros.wait_for(followed, limits['follow_timeout_s'])
    evidence.check('track at the new position', distance is not None, distance,
                   f"<= {limits['position_tolerance_m']} within {limits['follow_timeout_s']} s",
                   details={'waited_s': time.monotonic() - start})
    assert not evidence.failures, evidence.summary()
