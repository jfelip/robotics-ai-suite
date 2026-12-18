# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Task plugin base class, declarative reset actions, and dynamic loader."""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import importlib
from typing import Any, Dict, List, Optional, Sequence


@dataclass(frozen=True)
class TaskAction:
    """Base type for declarative simulation actions produced by Task.reset()."""


@dataclass(frozen=True)
class ResetWorldAction(TaskAction):
    """Reset the physics simulation world to its initial state."""


@dataclass(frozen=True)
class SetBodyPoseAction(TaskAction):
    """Move a body in the physics simulation to a world pose."""

    body_name: str
    pos: Sequence[float]
    rot: Sequence[float] = (0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class SetBodyJointsAction(TaskAction):
    """Set joint positions for an articulated body."""

    body_name: str
    joint_values: Sequence[float]
    joint_indices: Optional[Sequence[int]] = None
    body_id: Optional[int] = None


@dataclass(frozen=True)
class AttachBodyAction(TaskAction):
    """Rigidly weld a child body link to a parent body link at their current relative pose."""

    parent_body: str
    parent_link: str
    child_body: str
    child_link: str
    disable_collisions: bool = True
    max_force: float = 0.0


@dataclass(frozen=True)
class DetachBodyAction(TaskAction):
    """Release a rigid weld attachment on a child body."""

    child_body: str


@dataclass
class TaskEvaluation:
    """Structured outcome returned on each Task evaluation tick."""

    status: str
    score: float
    done: bool
    success: bool
    elapsed_s: float
    breakdown: Dict[str, Any] = field(default_factory=dict)
    reason: str = ''

    def to_dict(self) -> Dict[str, Any]:
        """Serialize evaluation fields into a JSON-compatible dictionary."""
        return {
            'status': self.status,
            'score': float(self.score),
            'done': bool(self.done),
            'success': bool(self.success),
            'elapsed_s': float(self.elapsed_s),
            'breakdown': dict(self.breakdown),
            'reason': self.reason,
        }


class TaskInterface(ABC):
    """Abstract base class implemented by RPP Environment Tasks."""

    def __init__(self, params: Optional[Dict[str, Any]] = None) -> None:
        self.params: Dict[str, Any] = dict(params or {})
        self._last_eval: Optional[TaskEvaluation] = None

    @abstractmethod
    def reset(
        self,
        seed: Optional[int] = None,
        robot_name: str = '',
    ) -> List[TaskAction]:
        """Randomize task state and return declarative simulation reset actions."""

    @abstractmethod
    def evaluate(
        self,
        sim_state: Dict[str, Any],
        wrenches: Dict[str, Any],
        elapsed_s: float,
    ) -> TaskEvaluation:
        """Evaluate current simulation state and return structured progress/score."""

    def is_done(self) -> bool:
        """Return True once the most recent evaluation marks the trial finished."""
        return bool(self._last_eval is not None and self._last_eval.done)

    def get_status(self) -> Dict[str, Any]:
        """Return the latest JSON-serializable task status snapshot."""
        if self._last_eval is None:
            return {'status': 'idle', 'score': 0.0, 'done': False, 'success': False}
        return self._last_eval.to_dict()


def load_task_plugin(
    plugin_spec: str,
    params: Optional[Dict[str, Any]] = None,
) -> TaskInterface:
    """Instantiate a TaskInterface subclass from a 'module.path:ClassName' string."""
    if ':' not in plugin_spec:
        raise ValueError(
            f"Invalid task plugin spec '{plugin_spec}'; expected 'module.path:ClassName'"
        )
    module_name, _, class_name = plugin_spec.partition(':')
    module = importlib.import_module(module_name)
    cls = getattr(module, class_name, None)
    if cls is None or not isinstance(cls, type) or not issubclass(cls, TaskInterface):
        raise TypeError(
            f"Plugin '{plugin_spec}' must reference a TaskInterface subclass"
        )
    return cls(params=params)
