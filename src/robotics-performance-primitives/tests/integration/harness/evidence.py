# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Evidence of each live test: every measured value next to its limit."""

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional


def _plain(value: Any) -> Any:
    """JSON-safe copy of numpy values, tuples and non-finite floats."""
    if hasattr(value, 'tolist'):
        value = value.tolist()
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


class Evidence:
    """Checks and notes of one test, written as JSON next to the JUnit report."""

    def __init__(self, test: str) -> None:
        self.test = test
        self.checks: List[Dict[str, Any]] = []
        self.notes: Dict[str, Any] = {}

    def check(self, name: str, ok: bool, value: Any = None, limit: Any = None,
              details: Optional[Any] = None) -> bool:
        """Record one pass/fail check; returns ok."""
        self.checks.append({'name': name, 'ok': bool(ok),
                            'verdict': 'pass' if ok else 'fail', 'value': _plain(value),
                            'limit': _plain(limit), 'details': _plain(details)})
        return bool(ok)

    def graded(self, name: str, value: float, pass_max: float, warn_max: float,
               reason: Optional[str] = None, **kw: Any) -> str:
        """Check value <= pass_max (pass), <= warn_max (warn: reported, not failed), or fail.

        Returns the verdict. NaN fails.
        """
        if value is None or not value <= warn_max:
            verdict = 'fail'
        elif value <= pass_max:
            verdict = 'pass'
        else:
            verdict = 'warn'
        entry = {'name': name, 'ok': verdict != 'fail', 'verdict': verdict,
                 'value': _plain(value),
                 'limit': f'pass <= {pass_max}, warn <= {warn_max}',
                 'details': _plain(kw.get('details'))}
        if reason:
            entry['reason'] = reason
        self.checks.append(entry)
        return verdict

    def graded_min(self, name: str, value: float, pass_min: float, warn_min: float,
                   reason: Optional[str] = None, **kw: Any) -> str:
        """Check value >= pass_min (pass), >= warn_min (warn: reported, not failed), or fail.

        Returns the verdict. NaN fails.
        """
        if value is None or not value >= warn_min:
            verdict = 'fail'
        elif value >= pass_min:
            verdict = 'pass'
        else:
            verdict = 'warn'
        entry = {'name': name, 'ok': verdict != 'fail', 'verdict': verdict,
                 'value': _plain(value),
                 'limit': f'pass >= {pass_min}, warn >= {warn_min}',
                 'details': _plain(kw.get('details'))}
        if reason:
            entry['reason'] = reason
        self.checks.append(entry)
        return verdict

    def advisory(self, name: str, ok: bool, value: Any, limit: Any,
                 reason: Optional[str] = None, **kw: Any) -> bool:
        """Record a check that warns when it does not hold, and never fails the test."""
        entry = {'name': name, 'ok': True, 'verdict': 'pass' if ok else 'warn',
                 'value': _plain(value), 'limit': _plain(limit),
                 'details': _plain(kw.get('details'))}
        if reason:
            entry['reason'] = reason
        self.checks.append(entry)
        return bool(ok)

    def at_most(self, name: str, value: float, limit: float, **kw: Any) -> bool:
        """Check value <= limit (NaN fails)."""
        return self.check(name, value is not None and value <= limit, value, f'<= {limit}', **kw)

    def at_least(self, name: str, value: float, limit: float, **kw: Any) -> bool:
        """Check value >= limit (NaN fails)."""
        return self.check(name, value is not None and value >= limit, value, f'>= {limit}', **kw)

    def note(self, key: str, value: Any) -> None:
        """Record a measured value that has no limit."""
        self.notes[key] = _plain(value)

    @property
    def warnings(self) -> List[Dict[str, Any]]:
        """The checks that passed with a warning."""
        return [c for c in self.checks if c.get('verdict') == 'warn']

    def warning_lines(self) -> List[str]:
        """Human-readable warning lines including value, limit, and reason."""
        lines = []
        for c in self.warnings:
            line = f"{c['name']}: {c['value']} (limit {c['limit']})"
            if c.get('reason'):
                line += f" — {c['reason']}"
            elif c.get('details'):
                line += f" {c['details']}"
            lines.append(line)
        return lines

    @property
    def failures(self) -> List[Dict[str, Any]]:
        """The failed checks."""
        return [c for c in self.checks if not c['ok']]

    def summary(self) -> str:
        """One line per failed check, for the assertion message."""
        return '\n'.join(f"{c['name']}: {c['value']} (limit {c['limit']})"
                         + (f" {c['details']}" if c['details'] else '')
                         for c in self.failures)

    def write(self, directory: Path) -> Path:
        """Write ``<test>.json`` into the directory."""
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / (self.test.replace('/', '_').replace('::', '__') + '.json')
        path.write_text(json.dumps({'test': self.test, 'passed': not self.failures,
                                    'checks': self.checks, 'notes': self.notes},
                                   indent=2, sort_keys=True), encoding='utf-8')
        return path
