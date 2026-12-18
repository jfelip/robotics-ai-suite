# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import viser
import numpy as np
from typing import List, Any

class ContactVisualizer:
    def __init__(self, server: viser.ViserServer):
        self._server = server
        self._batch_handle = None  # Single handle for all contacts as batched line segments

    def update(self, contacts: List[Any]):
        """Update contact visualization using batched line segments."""
        if not contacts:
            if self._batch_handle:
                self._batch_handle.remove()
                self._batch_handle = None
            return

        # Build batched points and colors arrays
        num_contacts = len(contacts)
        points = np.zeros((num_contacts, 2, 3), dtype=np.float32)
        
        scale = 0.1
        for i, contact in enumerate(contacts):
            # Write directly into pre-allocated array (no intermediate arrays)
            px, py, pz = contact.position.x, contact.position.y, contact.position.z
            nx, ny, nz = contact.normal.x, contact.normal.y, contact.normal.z
            
            # Normalize normal
            norm = (nx*nx + ny*ny + nz*nz) ** 0.5
            if norm > 1e-6:
                nx /= norm; ny /= norm; nz /= norm
            
            points[i, 0, 0] = px;  points[i, 0, 1] = py;  points[i, 0, 2] = pz
            points[i, 1, 0] = px - nx*scale
            points[i, 1, 1] = py - ny*scale
            points[i, 1, 2] = pz - nz*scale

        # Create or update single batched line segment
        if self._batch_handle is None:
            self._batch_handle = self._server.scene.add_line_segments(
                "/contacts/batch",
                points=points,
                colors=(255, 165, 0),  # Orange for contacts
                line_width=3.0,
            )
        else:
            self._batch_handle.points = points

    def clear(self):
        if self._batch_handle:
            self._batch_handle.remove()
            self._batch_handle = None
