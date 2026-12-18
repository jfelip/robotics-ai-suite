# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Joint-command idle and timeout hold policy for physics_sim."""

from typing import Callable, Dict, Hashable, List, Optional, Sequence, Tuple

DEFAULT_COMMAND_TIMEOUT_S = 0.25


class CommandHoldPolicy:
    """Resolve position-hold targets when a joint command stream is idle.

    Handles two idle states consistently across all physics providers:

    1. Before any command arrives: hold the configured initial pose when
       ``hold_initial_pose`` is enabled (or fall back to the provider's own
       idle command if it supplies one).
    2. After a command stream times out: latch the current joint positions
       once on the transition to idle and hold them until a fresh command
       arrives or the state is cleared.
    """

    def __init__(self, hold_on_timeout: bool = True) -> None:
        """Create a hold policy.

        Args:
            hold_on_timeout: Whether to latch and hold current joint positions
                when an active command stream times out.
        """
        self._hold_on_timeout = bool(hold_on_timeout)
        self._latched_targets: Dict[Tuple[int, Hashable], List[float]] = {}

    def on_active_command(self, body_id: int, group_key: Hashable) -> None:
        """Clear any latched hold target once a fresh command arrives.

        Args:
            body_id: Body identifier.
            group_key: Subscriber/group identifier within the body.
        """
        self._latched_targets.pop((body_id, group_key), None)

    def clear_body(self, body_id: int) -> None:
        """Clear all latched targets belonging to a body.

        Args:
            body_id: Body identifier whose latched targets should be removed.
        """
        stale = [key for key in self._latched_targets if key[0] == body_id]
        for key in stale:
            del self._latched_targets[key]

    def clear_all(self) -> None:
        """Clear all latched hold targets (for example on simulation reset)."""
        self._latched_targets.clear()

    def resolve_idle_command(
        self,
        body_id: int,
        group_key: Hashable,
        *,
        has_received_cmd: bool,
        hold_initial_pose: bool,
        joint_indices: Sequence[int],
        initial_positions: Optional[Sequence[float]],
        read_current_positions: Callable[[], Sequence[float]],
        provider_idle_cmd: Optional[Sequence[float]] = None,
    ) -> Optional[List[float]]:
        """Return a joint-position hold command for an idle subscriber, or None.

        Args:
            body_id: Body identifier.
            group_key: Subscriber/group identifier within the body.
            has_received_cmd: True if this subscriber has received at least one
                valid command since startup or the last reset.
            hold_initial_pose: True if the body configured ``hold_initial_pose``.
            joint_indices: Ordered joint indices managed by the subscriber.
            initial_positions: Full per-joint initial positions for the body,
                if known.
            read_current_positions: Zero-arg callback returning current joint
                positions matching ``joint_indices``.
            provider_idle_cmd: Optional override returned by the provider's
                ``get_idle_joint_command`` hook.

        Returns:
            List of target joint positions to apply in ``joint_pos`` mode, or
            ``None`` if no hold command should be sent.
        """
        if provider_idle_cmd is not None:
            return [float(v) for v in provider_idle_cmd]

        key = (body_id, group_key)
        if not has_received_cmd:
            if not hold_initial_pose:
                return None
            if initial_positions is not None and all(
                0 <= idx < len(initial_positions) for idx in joint_indices
            ):
                return [float(initial_positions[idx]) for idx in joint_indices]
            if key not in self._latched_targets:
                self._latched_targets[key] = [float(v) for v in read_current_positions()]
            return list(self._latched_targets[key])

        if not self._hold_on_timeout:
            return None

        if key not in self._latched_targets:
            self._latched_targets[key] = [float(v) for v in read_current_positions()]
        return list(self._latched_targets[key])
