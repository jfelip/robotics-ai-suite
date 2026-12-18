# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Single-threaded, cached replacement of the physicalai OpenVINO tokenizer."""

from __future__ import annotations

from pathlib import Path

import numpy as np


class CappedCachedTokenizer:
    """Drop-in replacement for physicalai's ``OVTokenizer`` preprocessor.

    ``OVTokenizer`` hardcodes ``OpenVINOAdapter(device="CPU")`` with no thread config,
    so its oneTBB pool defaults to spinning across every visible CPU. The task prompt is
    fixed for nearly the whole run, so re-tokenizing it every replan tick is wasted work
    that also keeps that pool spinning. This wrapper (a) caps the compiled tokenizer
    model to 1 thread and (b) caches the tokenized output per unique task string, so the
    underlying model is only invoked when the task prompt actually changes.
    """

    def __init__(self, artifact: Path) -> None:
        import openvino_tokenizers  # noqa: F401  (registers the OV tokenizer extension)
        from physicalai.inference.adapters import OpenVINOAdapter

        self._adapter = OpenVINOAdapter(device="CPU", INFERENCE_NUM_THREADS="1")
        self._adapter.load(Path(artifact))
        if len(self._adapter.input_names) != 1:
            raise ValueError(
                "Expected exactly one input for the OV tokenizer, but got "
                f"{len(self._adapter.input_names)}"
            )
        self._input_name = self._adapter.input_names[0]
        self._cache_key: tuple[str, ...] | None = None
        self._cache_value: dict[str, np.ndarray] | None = None

    def __call__(self, inputs: dict) -> dict:
        from physicalai.inference.constants import TASK, TOKENIZED_PROMPT, TOKENIZED_PROMPT_MASK

        batch_tasks = inputs[TASK]
        outputs = dict(inputs)
        outputs.pop(TASK)

        key = tuple(batch_tasks)
        if key != self._cache_key:
            adapter_output = self._adapter.predict({self._input_name: batch_tasks})
            self._cache_value = {
                TOKENIZED_PROMPT: adapter_output["input_ids"],
                TOKENIZED_PROMPT_MASK: adapter_output["attention_mask"].astype(np.bool_),
            }
            self._cache_key = key

        outputs.update(self._cache_value)
        return outputs


def cap_and_cache_tokenizer(model) -> None:
    """Replace any ``OVTokenizer`` in ``model.preprocessors`` with the capped, cached one."""
    try:
        from physicalai.inference.preprocessors.ov_tokenizer import OVTokenizer
    except Exception:  # pragma: no cover - tokenizer preprocessor not installed
        return
    for index, processor in enumerate(model.preprocessors):
        if isinstance(processor, OVTokenizer):
            model.preprocessors[index] = CappedCachedTokenizer(processor._artifact)
