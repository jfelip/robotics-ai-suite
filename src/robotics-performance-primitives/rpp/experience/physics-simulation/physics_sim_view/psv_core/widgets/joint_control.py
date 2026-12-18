# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import logging
import viser
from typing import Callable, Dict, Any, List, Optional

_log = logging.getLogger(__name__)


class JointControlWidget:
    def __init__(self, server: viser.ViserServer, command_callback: Callable[[str, str, str, Dict[str, float]], None], switch_callback: Callable[[List[str], List[str]], None]):
        self._server = server
        self._command_callback = command_callback # (controller_name, controller_type, topic, joint_values)
        self._switch_callback = switch_callback # (start, stop)
        self._folder = self._server.gui.add_folder("Joint Control")
        
        self._groups: Dict[str, Any] = {} # controller_name -> {folder, checkbox, topic_dropdown, sliders: {name: handle}, joint_limits: {name: (min, max)}}
        self._joint_slider_map: Dict[str, List[Any]] = {} # joint_name -> [slider_handle]
        self._suppress_callback = False
        # Deduplication: skip update_groups when the controller data
        # (group keys + controller names + states) hasn't changed.
        self._last_info_fingerprint: Optional[str] = None

    @staticmethod
    def _fingerprint(controllers_info: Dict[str, Any]) -> str:
        """Compute a lightweight fingerprint of the controller data.

        Covers group keys, controller names, types and states — anything
        whose change would require a GUI rebuild or property update.
        """
        parts: list[str] = []
        for gk in sorted(controllers_info.keys()):
            ctrls = controllers_info[gk].get('controllers', {})
            ctrl_parts = []
            for cn in sorted(ctrls.keys()):
                ci = ctrls[cn]
                ctrl_parts.append(f"{cn}:{ci.get('type','')}:{ci.get('state','')}")
            parts.append(f"{gk}=[{','.join(ctrl_parts)}]")
        return '|'.join(parts)

    def update_groups(self, controllers_info: Dict[str, Any], joint_limits: Dict[str, tuple], velocity_limits: Dict[str, float]):
        """
        controllers_info: dict of group_key -> {
            'group_name': str,
            'joints': [str],
            'controllers': {
                'ctrl_name': {'type': str, 'state': str, 'topics': [str], 'default_topic': str}
            }
        }
        """
        # --- Deduplication: skip entirely when nothing changed ---
        fp = self._fingerprint(controllers_info)
        if fp == self._last_info_fingerprint:
            return
        self._last_info_fingerprint = fp

        current_keys = set(controllers_info.keys())
        existing_keys = set(self._groups.keys())

        # Remove stale groups
        for key in existing_keys - current_keys:
            try:
                self._groups[key]['folder'].remove()
            except Exception:
                pass
            del self._groups[key]

        # Add/Update groups
        for key, info in controllers_info.items():
            if key not in self._groups:
                self._create_group(key, info, joint_limits, velocity_limits)
            else:
                group = self._groups[key]
                current_ctrls = info['controllers']
                
                # Check if controller list changed (names)
                if set(group['checkboxes'].keys()) != set(current_ctrls.keys()):
                    try:
                        group['folder'].remove()
                    except Exception:
                        pass
                    del self._groups[key]
                    self._create_group(key, info, joint_limits, velocity_limits)
                    continue

                # Determine active controller
                active_ctrl_name = None
                active_ctrl_info = None
                for c_name, c_info in current_ctrls.items():
                    if c_info['state'] == 'active':
                        active_ctrl_name = c_name
                        active_ctrl_info = c_info
                        break
                
                if not active_ctrl_name and current_ctrls:
                    # Fallback to first one (sorted)
                    sorted_names = sorted(current_ctrls.keys())
                    active_ctrl_name = sorted_names[0]
                    active_ctrl_info = current_ctrls[active_ctrl_name]

                group['active_controller'] = active_ctrl_name
                group['type'] = active_ctrl_info['type'] if active_ctrl_info else 'unknown'
                
                # Determine mode (Position vs Velocity)
                is_velocity = "Velocity" in group['type']
                group['mode'] = 'velocity' if is_velocity else 'position'

                # Update slider limits based on mode
                self._suppress_callback = True
                try:
                    for j_name, slider in group['sliders'].items():
                        if is_velocity:
                            v_lim = velocity_limits.get(j_name, 1.0)
                            slider.min = -v_lim
                            slider.max = v_lim
                        else:
                            p_lim = joint_limits.get(j_name, (-3.14, 3.14))
                            slider.min = p_lim[0]
                            slider.max = p_lim[1]
                finally:
                    self._suppress_callback = False

                # Update checkbox states
                self._suppress_callback = True
                try:
                    for c_name, c_info in current_ctrls.items():
                        is_active = c_info['state'] == 'active'
                        cb = group['checkboxes'][c_name]
                        if cb.value != is_active:
                            cb.value = is_active
                finally:
                    self._suppress_callback = False
                
                # Update topics
                if active_ctrl_info:
                    if group['topic_dropdown'].options != active_ctrl_info['topics']:
                        group['topic_dropdown'].options = active_ctrl_info['topics']
                        if active_ctrl_info['default_topic'] in active_ctrl_info['topics']:
                            group['topic_dropdown'].value = active_ctrl_info['default_topic']

        # Rebuild joint slider map and cache mode on sliders
        self._joint_slider_map = {}
        for g_name, group in self._groups.items():
            mode = group.get('mode', 'position')
            for j_name, slider in group['sliders'].items():
                # Cache mode on slider for fast lookup in update_joint
                slider._cached_mode = mode
                if j_name not in self._joint_slider_map:
                    self._joint_slider_map[j_name] = []
                self._joint_slider_map[j_name].append(slider)

    def _create_group(self, key: str, info: Dict[str, Any], joint_limits: Dict[str, tuple], velocity_limits: Dict[str, float]):
        display_name = info.get('group_name', key)
        with self._folder:
            folder = self._server.gui.add_folder(f"{display_name}")
        
        try:
            self._create_group_contents(key, folder, info, joint_limits, velocity_limits)
        except Exception as exc:
            _log.warning("Failed to create joint control group '%s': %s", key, exc)
            # Remove the orphaned folder so it doesn't accumulate
            try:
                folder.remove()
            except Exception:
                pass

    def _create_group_contents(self, key: str, folder, info: Dict[str, Any], joint_limits: Dict[str, tuple], velocity_limits: Dict[str, float]):
        """Inner helper — separated so _create_group can catch and clean up."""
        checkboxes = {}
        current_ctrls = info['controllers']
        
        # Determine active controller for initial setup
        active_ctrl_name = None
        active_ctrl_info = None
        for c_name, c_info in current_ctrls.items():
            if c_info['state'] == 'active':
                active_ctrl_name = c_name
                active_ctrl_info = c_info
                break
        
        if not active_ctrl_name and current_ctrls:
            sorted_names = sorted(current_ctrls.keys())
            active_ctrl_name = sorted_names[0]
            active_ctrl_info = current_ctrls[active_ctrl_name]

        # Determine mode
        ctrl_type = active_ctrl_info['type'] if active_ctrl_info else 'unknown'
        is_velocity = "Velocity" in ctrl_type
        mode = 'velocity' if is_velocity else 'position'

        with folder:
            # Active Checkboxes
            for c_name in sorted(current_ctrls.keys()):
                c_info = current_ctrls[c_name]
                is_active = c_info['state'] == "active"
                # Use a shorter label if possible, or just name
                cb = self._server.gui.add_checkbox(f"{c_name}", is_active)
                checkboxes[c_name] = cb
                
                @cb.on_update
                def _(event, cn=c_name):
                    if not self._suppress_callback:
                        if event.target.value:
                            # Radio behavior: stop others in this group
                            stop_list = [k for k, v in checkboxes.items() if k != cn and v.value]
                            self._switch_callback([cn], stop_list)
                        else:
                            self._switch_callback([], [cn])

            enable_cb = self._server.gui.add_checkbox("Enable Control", False)
            
            topics = []
            default_topic = "Unknown"
            if active_ctrl_info:
                topics = active_ctrl_info['topics']
                default_topic = active_ctrl_info['default_topic']
            
            if not topics:
                topics = ["Unknown"]
                
            topic_dropdown = self._server.gui.add_dropdown(
                "Topic", options=topics, initial_value=default_topic, disabled=True
            )
            
            @enable_cb.on_update
            def _(event):
                enabled = event.target.value
                topic_dropdown.disabled = not enabled
                
                # Check current mode from group state
                group = self._groups.get(key)
                is_vel_mode = False
                if group:
                    is_vel_mode = group.get('mode') == 'velocity'
                
                self._suppress_callback = True
                try:
                    for j_name, s in sliders.items():
                        s.disabled = not enabled
                        if enabled and is_vel_mode:
                            # Reset to 0 for velocity control
                            s.value = 0.0
                            # Ensure limits are correct (though update_groups should have handled it)
                            v_lim = velocity_limits.get(j_name, 1.0)
                            s.min = -v_lim
                            s.max = v_lim
                finally:
                    self._suppress_callback = False

            sliders = {}
            for j_name in info['joints']:
                if is_velocity:
                    v_lim = velocity_limits.get(j_name, 1.0)
                    min_val, max_val = -v_lim, v_lim
                else:
                    min_val, max_val = joint_limits.get(j_name, (-3.14, 3.14))
                    
                slider = self._server.gui.add_slider(
                    label=j_name, min=min_val, max=max_val, step=0.001, initial_value=0.0, disabled=True
                )
                # Cache mode on slider for fast lookup in update_joint
                slider._cached_mode = mode
                sliders[j_name] = slider
                
                @slider.on_update
                def _(event, j=j_name):
                    if not self._suppress_callback and enable_cb.value:
                        # Gather all values
                        values = {k: v.value for k, v in sliders.items()}
                        # Get current active controller
                        g = self._groups[key]
                        ac_name = g.get('active_controller')
                        ac_type = g.get('type')
                        if ac_name:
                            self._command_callback(ac_name, ac_type, topic_dropdown.value, values)

        self._groups[key] = {
            'folder': folder,
            'checkboxes': checkboxes,
            'checkbox': enable_cb,
            'topic_dropdown': topic_dropdown,
            'sliders': sliders,
            'active_controller': active_ctrl_name,
            'type': ctrl_type,
            'mode': mode
        }

    def update_joint(self, name: str, position: float, velocity: float):
        """Update slider value externally."""
        if name not in self._joint_slider_map:
            return
            
        self._suppress_callback = True
        try:
            for slider in self._joint_slider_map[name]:
                # Only update if disabled (Enable Control is False)
                # When enabled, user is controlling and we don't override
                if slider.disabled:
                    # Check mode from parent group - use cached slider_group_map if available
                    mode = getattr(slider, '_cached_mode', 'position')
                    if mode == 'velocity':
                        slider.value = velocity
                    else:
                        slider.value = position
        finally:
            self._suppress_callback = False

    def publish_enabled_commands(self):
        """Publish commands for all groups with Enable Control checked.
        
        Called periodically to ensure constant command rate even without slider changes.
        """
        for key, group in self._groups.items():
            enable_cb = group.get('checkbox')
            if not enable_cb or not enable_cb.value:
                continue
            
            # Gather current slider values
            sliders = group.get('sliders', {})
            values = {k: v.value for k, v in sliders.items()}
            
            # Get controller info
            ac_name = group.get('active_controller')
            ac_type = group.get('type', '')
            topic = group.get('topic_dropdown')
            topic_value = topic.value if topic else 'Unknown'
            
            if ac_name and topic_value != 'Unknown':
                self._command_callback(ac_name, ac_type, topic_value, values)
