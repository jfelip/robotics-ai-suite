# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import importlib
from importlib.metadata import entry_points


PROVIDER_MODULES = {
}
PROVIDER_ENTRY_POINT_GROUP = "physics_sim.providers"


def provider_names():
    names = set(PROVIDER_MODULES)
    names.update(entry.name for entry in entry_points().select(group=PROVIDER_ENTRY_POINT_GROUP))
    return sorted(names)


def load_provider_type(provider_name):
    registered = entry_points().select(
        group=PROVIDER_ENTRY_POINT_GROUP, name=provider_name
    )
    if registered:
        return next(iter(registered)).load()

    if provider_name not in PROVIDER_MODULES:
        raise KeyError(
            f"Unknown physics provider '{provider_name}'. Available providers: {provider_names()}"
        )
    module_name, type_name = PROVIDER_MODULES[provider_name]
    try:
        module = importlib.import_module(module_name)
        return getattr(module, type_name)
    except (ImportError, AttributeError) as exc:
        raise ImportError(
            f"Requested physics engine '{provider_name}' is unavailable. "
            f"Failed to load provider '{module_name}.{type_name}'."
        ) from exc
