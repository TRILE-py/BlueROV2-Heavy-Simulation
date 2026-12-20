"""A focused keyboard joystick for the local ArduSub SITL."""

import argparse
import ctypes
import math
import signal
import time
import tkinter as tk
from tkinter import ttk

from pymavlink import mavutil


PORT = 14679
PERIOD_MS = 50
LINK_TIMEOUT = 2.5
NEUTRAL = (0, 0, 500, 0)
MOTION = {'w', 's', 'a', 'd', 'Up', 'Down', 'Left', 'Right', 'q', 'e', 'r', 'f'}
GAIN_BUTTONS = {'equal': (11, 42), 'KP_Add': (11, 42),
                'minus': (12, 43), 'KP_Subtract': (12, 43)}
CAMERA_BUTTONS = {'i': (10, 22), 'k': (9, 23), 'o': (7, 21)}
LIGHT_BUTTONS = {'bracketleft': (13, 33), 'bracketright': (14, 32)}
BUTTON_PARAMS = tuple(f'BTN{i}_FUNCTION' for i in (7, 9, 10, 11, 12, 13, 14))
MODES = {'5': (22, 'PosHoldDistance'), '1': (19, 'Manual'), '2': (0, 'Stabilize'),
         '3': (2, 'Depth Hold'), '4': (16, 'Position Hold')}
MODE_NAMES = dict(MODES.values())
KEYS = (MOTION | set(GAIN_BUTTONS) | set(CAMERA_BUTTONS) | set(LIGHT_BUTTONS)
        | set(MODES) | {'l', 'space', 'Escape', 'F8', 'F9'})


class XKeyboard:
    """Read physical key states independently of X11's auto-repeat events."""

    def __init__(self, display_name):
        self.x11 = ctypes.CDLL('libX11.so.6')
        self.x11.XOpenDisplay.restype = ctypes.c_void_p
        self.display = ctypes.c_void_p(self.x11.XOpenDisplay(display_name.encode()))
        if not self.display:
            raise RuntimeError('Không mở được kết nối X11 của cửa sổ bàn phím.')
        self.codes = {
            name: self.x11.XKeysymToKeycode(self.display, self.x11.XStringToKeysym(name.encode()))
            for name in KEYS
        }

    def pressed(self):
        state = (ctypes.c_ubyte * 32)()
        self.x11.XQueryKeymap(self.display, state)
        return {name for name, code in self.codes.items()
                if code and state[code // 8] & (1 << (code % 8))}

    def close(self):
        self.x11.XCloseDisplay(self.display)


def manual_axes(keys, gain):
    def direction(positive, negative):
        return int(positive in keys) - int(negative in keys)

    extension = round(400 * gain) if gain is not None else 0
    return (
        1000 * direction('w', 's'),
        1000 * direction('d', 'a'),
        500 + 500 * direction('Up', 'Down'),
        1000 * direction('Right', 'Left'),
        extension * direction('r', 'f'),
        extension * direction('e', 'q'),
    )


class ParameterPanel:
    def __init__(self, node, service, launch_argument):
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically

        self.launch_argument = launch_argument
        self.node = node
        self.domain = node.context.get_domain_id()
        self.get_request = GetParameters.Request
        self.set_request = SetParametersAtomically.Request
        self.get_client = node.create_client(GetParameters, f"{service}/get_parameters")
        self.set_client = node.create_client(
            SetParametersAtomically, f"{service}/set_parameters_atomically")
        self.synced = None
        self.future = None
        self.next_read = 0.0

    def set_available(self, available):
        for control in self.controls:
            control.configure(state='normal' if available else 'disabled')
        if not available:
            self.synced = None
            if self.node.count_publishers('/clock'):
                self.status.set(f'Khởi động mô phỏng với {self.launch_argument}:=true.')
            else:
                self.status.set(f'Chưa thấy mô phỏng trong ROS domain {self.domain}. '
                                'Đối chiếu ROS_DOMAIN_ID của launch.')

    def tick(self, now):
        from rclpy.parameter import Parameter

        values = self.values()
        if self.future is not None:
            if not self.future.done():
                if now - self.sent_at < 1.5:
                    return
                self.client.remove_pending_request(self.future)
                self.future = None
                self.set_available(False)
            else:
                reply = self.future.result()
                self.future = None
                if self.client is self.get_client:
                    observed = self.read_values(reply.values)
                    if self.synced is None or values == self.synced:
                        self.load_values(observed)
                        values = observed
                    self.synced = observed
                    self.set_available(True)
                    self.show_state(observed)
                elif reply.result.successful:
                    self.synced = self.sent
                    self.show_state(self.sent)
                else:
                    self.status.set(f'Lệnh bị từ chối · {reply.result.reason}')
                    self.load_values(self.synced)
                    return

        if not self.get_client.service_is_ready() or not self.set_client.service_is_ready():
            self.set_available(False)
            return
        if self.synced is not None and values != self.synced:
            request = self.set_request()
            request.parameters = [Parameter(name, value=value).to_parameter_msg()
                                  for name, value in zip(self.names, values)]
            self.client = self.set_client
            self.sent = values
        elif now >= self.next_read:
            request = self.get_request(names=self.names)
            self.client = self.get_client
            self.next_read = now + .5
        else:
            return
        self.future = self.client.call_async(request)
        self.sent_at = now


class CurrentPanel(ParameterPanel):
    names = ['enabled', 'speed', 'heading']

    def __init__(self, parent, node):
        super().__init__(node, '/rov2_ocean_current', 'current')
        self.enabled = tk.BooleanVar(value=False)
        self.speed = tk.DoubleVar(value=0.0)
        self.heading = tk.DoubleVar(value=0.0)
        self.status = tk.StringVar()

        panel = ttk.LabelFrame(parent, text='Dòng chảy', padding=8)
        panel.grid(row=0, column=0, sticky='nsew', padx=(0, 5))
        panel.columnconfigure(1, weight=1)
        enable = ttk.Checkbutton(panel, text='Bật dòng chảy', variable=self.enabled, takefocus=False)
        enable.grid(row=0, columnspan=2, sticky='w')
        ttk.Label(panel, text='Vận tốc (m/s)').grid(row=1, column=0, sticky='w')
        ttk.Label(panel, text='Hướng tới (°)').grid(row=2, column=0, sticky='w')
        speed = tk.Scale(panel, from_=0, to=.30, resolution=.01, digits=3, orient='horizontal',
                         variable=self.speed, takefocus=False, highlightthickness=0)
        heading = tk.Scale(panel, from_=0, to=360, resolution=1, orient='horizontal',
                           variable=self.heading, takefocus=False, highlightthickness=0)
        speed.grid(row=1, column=1, sticky='ew')
        heading.grid(row=2, column=1, sticky='ew')
        ttk.Label(panel, text='0° Bắc · 90° Đông · 180° Nam · 270° Tây').grid(
            row=3, columnspan=2, sticky='w')
        ttk.Label(panel, textvariable=self.status, wraplength=360).grid(
            row=4, columnspan=2, sticky='w')
        self.controls = (enable, speed, heading)
        self.set_available(False)

    def values(self):
        return self.enabled.get(), self.speed.get(), self.heading.get()

    @staticmethod
    def read_values(values):
        return values[0].bool_value, values[1].double_value, values[2].double_value

    def load_values(self, values):
        self.enabled.set(values[0])
        self.speed.set(values[1])
        self.heading.set(values[2])

    def show_state(self, values):
        enabled, speed, heading = values
        effective = speed if enabled else 0.0
        self.status.set(f'{"Bật" if enabled else "Tắt"} · {effective:.2f} m/s · {heading:.0f}°')

class TurbidityPanel(ParameterPanel):
    names = ['enabled', 'ntu']

    def __init__(self, parent, node):
        super().__init__(node, '/rov2_turbidity', 'turbidity')
        self.enabled = tk.BooleanVar(value=True)
        self.ntu = tk.IntVar(value=0)
        self.text = tk.StringVar(value='0')
        self.status = tk.StringVar()
        self.input_error = tk.StringVar()
        panel = ttk.LabelFrame(parent, text='Độ đục nước', padding=8)
        panel.grid(row=0, column=1, sticky='nsew')
        panel.columnconfigure(0, weight=1)
        enable = ttk.Checkbutton(panel, text='Bật hiệu ứng', variable=self.enabled, takefocus=False)
        enable.grid(row=0, columnspan=3, sticky='w')
        slider = tk.Scale(panel, from_=0, to=500, resolution=1, orient='horizontal',
                          variable=self.ntu, command=self.move_slider, label='NTU',
                          takefocus=False, highlightthickness=0)
        slider.grid(row=1, columnspan=3, sticky='ew')
        self.entry = ttk.Entry(panel, textvariable=self.text, width=7)
        self.entry.grid(row=2, column=0, sticky='e')
        ttk.Label(panel, text='NTU').grid(row=2, column=1, padx=(4, 7))
        apply = ttk.Button(panel, text='Áp dụng', command=self.commit, takefocus=False)
        apply.grid(row=2, column=2)
        self.entry.bind('<Return>', self.commit)
        ttk.Label(panel, textvariable=self.input_error, foreground='#b42318').grid(
            row=3, columnspan=3, sticky='w')
        ttk.Label(panel, textvariable=self.status, wraplength=240).grid(
            row=4, columnspan=3, sticky='w')
        self.controls = enable, slider, self.entry, apply
        self.set_available(False)

    def commit(self, _event=None):
        try:
            value = int(self.text.get())
            if not 0 <= value <= 500:
                raise ValueError
        except ValueError:
            self.input_error.set('Nhập số nguyên từ 0 đến 500.')
            return 'break'
        self.ntu.set(value)
        self.text.set(str(value))
        self.input_error.set('')
        return 'break'

    def move_slider(self, value):
        self.text.set(str(int(float(value))))
        self.input_error.set('')

    def values(self):
        return self.enabled.get(), self.ntu.get()

    @staticmethod
    def read_values(values):
        return values[0].bool_value, values[1].integer_value

    def load_values(self, values):
        changed = self.ntu.get() != values[1]
        self.enabled.set(values[0])
        self.ntu.set(values[1])
        if changed and self.entry.focus_get() is not self.entry:
            self.text.set(str(values[1]))

    def show_state(self, values):
        enabled, ntu = values
        self.status.set(f'{"Bật" if enabled else "Tắt"} · {ntu} NTU')


class KeyboardPilot:
    def __init__(self, root, ping_warning=None, current=False, turbidity=False):
        self.root = root
        self.closing = False
        self.keyboard = XKeyboard(root.winfo_screen())
        self.mav = mavutil.mavlink
        self.link = mavutil.mavlink_connection(
            f'udpin:127.0.0.1:{PORT}', source_system=255,
            source_component=self.mav.MAV_COMP_ID_ONBOARD_COMPUTER,
        )
        self.target = None
        self.heartbeat = None
        self.last_heartbeat = 0.0
        self.was_connected = False
        self.enabled = False
        self.streaming = False
        self.previous_keys = set()
        self.params = {}
        self.last_request = 0.0
        self.gain = None
        self.light_pwm = 0
        self.light_sample = 0.0
        self.light_target = None
        self.light_resume = 1900
        self.light_pulse = 0.0
        self.status = tk.StringVar()
        self.input_status = tk.StringVar()
        self.ping_warning = ping_warning
        self.last_ping = None
        self.ping_status = tk.StringVar()
        self.ros_node = None
        self.current_panel = None
        self.turbidity_panel = None
        if ping_warning is not None or current or turbidity:
            import rclpy

            rclpy.init(args=[])
            self.ros_node = rclpy.create_node('rov2_keyboard')
        if ping_warning is not None:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Range

            self.ros_node.create_subscription(
                Range, '/rov2/altimeter/range', self.receive_ping, qos_profile_sensor_data)
        self.notice = tk.StringVar(value='Mở launch rov2_ardusub trước khi lái.')

        root.title('BlueROV2 · Bàn phím')
        root.resizable(False, False)
        frame = ttk.Frame(root, padding=16)
        frame.grid(sticky='nsew')
        ttk.Label(frame, textvariable=self.status, font=('TkDefaultFont', 12, 'bold')).grid(
            row=0, columnspan=2, sticky='w', pady=(0, 8))
        bindings = [
            ('W / S', 'Tiến / lùi'), ('A / D', 'Trái / phải'),
            ('↑ / ↓', 'Nổi / lặn'), ('← / →', 'Xoay trái / phải'),
            ('Q / E', 'Roll trái / phải'), ('R / F', 'Ngẩng / cúi'),
            ('+ / −', 'Gain của ArduSub'), ('1 / 2 / 3', 'Manual / Stabilize / Depth Hold'),
            ('4', 'Position Hold ↔ Depth Hold'),
            ('F8 / F9', 'Arm khi các trục ở giữa / Disarm'),
            ('I / K / O', 'Camera lên / xuống / về giữa'),
            ('L / [ / ]', 'Bật tắt / giảm / tăng độ sáng'),
            ('Space / Esc', 'Trung tính / gửi trung tính, Disarm và thoát'),
        ]
        for row, (keys, action) in enumerate(bindings, 1):
            ttk.Label(frame, text=keys, width=14).grid(row=row, column=0, sticky='w')
            ttk.Label(frame, text=action).grid(row=row, column=1, sticky='w')
        ttk.Separator(frame).grid(row=len(bindings) + 1, columnspan=2, sticky='ew', pady=8)
        ttk.Label(frame, textvariable=self.input_status).grid(row=len(bindings) + 2, columnspan=2, sticky='w')
        ttk.Label(frame, textvariable=self.notice, wraplength=380).grid(
            row=len(bindings) + 3, columnspan=2, sticky='w', pady=(4, 0))
        if ping_warning is not None:
            self.ping_label = ttk.Label(frame, textvariable=self.ping_status)
            self.ping_label.grid(row=len(bindings) + 4, columnspan=2, sticky='w', pady=(5, 0))
        if current or turbidity:
            panels = ttk.Frame(frame)
            panels.grid(row=len(bindings) + 5, columnspan=2, sticky='ew', pady=(9, 0))
            panels.columnconfigure((0, 1), weight=1)
            if current:
                self.current_panel = CurrentPanel(panels, self.ros_node)
            if turbidity:
                self.turbidity_panel = TurbidityPanel(panels, self.ros_node)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.bind('<FocusOut>', self.focus_lost)
        root.bind('<FocusIn>', self.focus_gained)
        root.after(PERIOD_MS, self.tick)

    def receive_ping(self, message):
        self.last_ping = (time.monotonic(), message.range)

    def show_ping(self, now):
        warning = False
        if self.last_ping is None or now - self.last_ping[0] > 1.5:
            text = 'Ping trước · Chờ dữ liệu'
        else:
            distance = self.last_ping[1]
            if distance == -math.inf:
                text, warning = 'Ping trước · QUÁ GẦN, dưới tầm đo', True
            elif not math.isfinite(distance):
                text = 'Ping trước · Không có hồi âm trong tầm đo'
            else:
                warning = distance <= self.ping_warning
                text = f'Ping trước · {distance:.2f} m'
                if warning:
                    text += f' · QUÁ GẦN (≤ {self.ping_warning:g} m)'
        self.ping_status.set(text)
        self.ping_label.configure(foreground='#b42318' if warning else '')

    def focus_lost(self, event):
        if event.widget is self.root:
            self.stop_stream()

    def focus_gained(self, event):
        if event.widget is self.root:
            self.enabled = False

    def connected(self, now):
        return self.heartbeat is not None and now - self.last_heartbeat <= LINK_TIMEOUT

    def armed(self):
        return self.heartbeat is not None and bool(
            self.heartbeat.base_mode & self.mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def read_messages(self, now):
        for _ in range(200):
            message = self.link.recv_match(blocking=False)
            if message is None:
                break
            sender = (message.get_srcSystem(), message.get_srcComponent())
            kind = message.get_type()
            if (kind == 'HEARTBEAT' and sender[1] == self.mav.MAV_COMP_ID_AUTOPILOT1
                    and message.type == self.mav.MAV_TYPE_SUBMARINE
                    and message.autopilot == self.mav.MAV_AUTOPILOT_ARDUPILOTMEGA):
                self.target = sender
                self.heartbeat = message
                self.last_heartbeat = now
            elif sender == self.target:
                if kind == 'PARAM_VALUE':
                    self.params[message.param_id] = message.param_value
                elif kind == 'SERVO_OUTPUT_RAW' and message.port == 0:
                    self.light_pwm = message.servo9_raw
                    self.light_sample = now
                elif kind == 'NAMED_VALUE_FLOAT' and message.name == 'PilotGain':
                    if 0.0 <= message.value <= 1.0:
                        self.gain = message.value
                elif kind == 'STATUSTEXT' and ('Gain' in message.text or message.severity <= 4):
                    self.notice.set(message.text)
                elif kind == 'COMMAND_ACK' and message.target_component in (
                    0, self.mav.MAV_COMP_ID_ONBOARD_COMPUTER,
                ):
                    name = {
                        self.mav.MAV_CMD_DO_SET_MODE: 'Chế độ',
                        self.mav.MAV_CMD_COMPONENT_ARM_DISARM: 'Arm/Disarm',
                    }.get(message.command)
                    if name:
                        result = self.mav.enums['MAV_RESULT'].get(message.result)
                        self.notice.set(f'{name} · {result.name if result else message.result}')

    def request_settings(self, now):
        if now - self.last_request < 1:
            return
        self.last_request = now
        if 'PHDS_ACTION' not in self.params:
            self.link.mav.param_request_read_send(*self.target, b'PHDS_ACTION', -1)
        for name in BUTTON_PARAMS:
            self.link.mav.param_request_read_send(*self.target, name.encode(), -1)
        self.link.mav.param_request_read_send(*self.target, b'SERVO9_FUNCTION', -1)
        if self.params.get('SERVO9_FUNCTION') == 181 and now - self.light_sample > 1:
            self.command(self.mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                         self.mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 100000)

    def send_manual(self, axes=NEUTRAL + (0, 0), buttons=0):
        x, y, z, yaw, pitch, roll = axes
        self.link.mav.manual_control_send(
            self.target[0], x, y, z, yaw, buttons, 0, 3, pitch, roll,
        )

    def command(self, command, *values):
        self.link.mav.command_long_send(
            *self.target, command, 0, *(list(values) + [0] * (7 - len(values))),
        )

    def stop_stream(self):
        self.enabled = False
        self.light_target = None
        if self.streaming:
            self.send_manual()
            self.streaming = False

    def light_buttons(self, edges, now):
        if (self.params.get('SERVO9_FUNCTION') != 181 or
                now - self.light_sample > 1 or not 1100 <= self.light_pwm <= 1900):
            self.light_target = None
            return 0
        if 'l' in edges:
            if self.light_target == 1100 or self.light_pwm == 1100:
                self.light_target = self.light_resume
            else:
                self.light_resume = self.light_pwm
                self.light_target = 1100
        adjustments = edges & LIGHT_BUTTONS.keys()
        if len(adjustments) == 1:
            self.light_target = None
            key = next(iter(adjustments))
        elif self.light_target is None:
            return 0
        elif (self.light_pwm <= 1100 if self.light_target == 1100
              else self.light_pwm >= self.light_target):
            self.light_target = None
            return 0
        elif now - self.light_pulse < .25:
            # Send released frames between native joystick button presses.
            return 0
        else:
            key = 'bracketleft' if self.light_target == 1100 else 'bracketright'
        index, function = LIGHT_BUTTONS[key]
        if self.params.get(f'BTN{index}_FUNCTION') != function:
            self.light_target = None
            return 0
        self.light_pulse = now
        return 1 << index

    def apply_keys(self, keys, edges, now):
        buttons = 0
        gain_keys = {GAIN_BUTTONS[key] for key in edges & GAIN_BUTTONS.keys()}
        if len(gain_keys) == 1:
            index, function = gain_keys.pop()
            if self.params.get(f'BTN{index}_FUNCTION') == function:
                buttons = 1 << index
            else:
                self.notice.set(f'BTN{index}_FUNCTION chưa khớp cấu hình gain của BlueROV2.')
        camera_keys = keys & CAMERA_BUTTONS.keys()
        if len(camera_keys) == 1:
            key = next(iter(camera_keys))
            index, function = CAMERA_BUTTONS[key]
            if (key != 'o' or key in edges) and self.params.get(f'BTN{index}_FUNCTION') == function:
                buttons |= 1 << index
        buttons |= self.light_buttons(edges, now)
        axes = manual_axes(keys & MOTION, self.gain) if self.armed() else NEUTRAL + (0, 0)
        self.send_manual(axes, buttons)
        self.streaming = True
        if 'F8' in edges and not keys & MOTION:
            self.command(self.mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        elif len(edges & MODES.keys()) == 1:
            key = next(iter(edges & MODES.keys()))
            if key == '5' and self.params.get('PHDS_ACTION') != 0:
                return
            mode = MODES[key][0]
            if key == '4' and self.heartbeat.custom_mode == mode:
                mode = MODES['3'][0]
            self.command(
                self.mav.MAV_CMD_DO_SET_MODE, self.mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode,
            )

    def tick(self):
        now = time.monotonic()
        # Check age before reading a fresh packet after a stalled GUI/event loop.
        if self.was_connected and not self.connected(now):
            self.stop_stream()
            self.params.clear()
            self.gain = None
        self.read_messages(now)
        connected = self.connected(now)
        self.was_connected = connected
        focus = self.root.focus_get()
        focused = focus is not None and focus.winfo_toplevel() == self.root
        editing_ntu = self.turbidity_panel is not None and focus is self.turbidity_panel.entry
        keys = self.keyboard.pressed()
        edges = keys - self.previous_keys
        self.previous_keys = keys

        if focused and 'Escape' in edges:
            self.close()
            return
        if not focused or not connected:
            self.stop_stream()
        elif 'F9' in edges or (not editing_ntu and 'space' in keys):
            self.enabled = False
            self.light_target = None
            self.send_manual()
            self.streaming = True
            if 'F9' in edges:
                self.command(self.mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        elif editing_ntu:
            self.stop_stream()
        elif self.enabled:
            self.apply_keys(keys, edges, now)
        elif not keys:
            # Require all controls released after startup, Space, or a focus/link interruption.
            self.enabled = True
            self.send_manual()
            self.streaming = True

        if connected:
            self.request_settings(now)
        mode = '—'
        if connected:
            mode = MODE_NAMES.get(self.heartbeat.custom_mode, mavutil.mode_string_v10(self.heartbeat))
        armed = ('Armed' if self.armed() else 'Disarmed') if connected else '—'
        gain = f'{self.gain:.0%}' if connected and self.gain is not None else '—'
        connection = 'Đã kết nối' if connected else 'Chờ MAVLink'
        self.status.set(f'{connection} · {armed} · {mode} · Gain {gain}')
        if not connected:
            state = 'Chờ heartbeat ArduSub trên UDP 14679.'
        elif not focused:
            state = 'Đã ngừng lái vì cửa sổ mất focus.'
        elif editing_ntu:
            state = 'Tạm ngừng lái khi nhập NTU.'
        elif not self.enabled:
            state = 'Trung tính · Nhả toàn bộ phím để lái tiếp.'
        else:
            state = 'Đang giữ: ' + (', '.join(sorted(keys & MOTION)) or 'trung tính')
        self.input_status.set(state)
        if self.ros_node is not None:
            import rclpy

            rclpy.spin_once(self.ros_node, timeout_sec=0)
        if self.ping_warning is not None:
            self.show_ping(now)
        if self.current_panel is not None:
            self.current_panel.tick(now)
        if self.turbidity_panel is not None:
            self.turbidity_panel.tick(now)
        self.root.after(PERIOD_MS, self.tick)

    def close(self):
        if self.closing:
            return
        self.closing = True
        if self.target:
            self.send_manual()
            if self.connected(time.monotonic()) and self.armed():
                self.command(self.mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self.link.close()
        self.keyboard.close()
        if self.ros_node is not None:
            import rclpy
            self.ros_node.destroy_node()
            rclpy.shutdown()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--turbidity', action='store_true', help='Show the NTU controls')
    parser.add_argument('--current', action='store_true', help='Show the Gazebo current controls')
    parser.add_argument('--ping-warning', type=float, metavar='METERS')
    options = parser.parse_args()
    if options.ping_warning is not None and not (
        math.isfinite(options.ping_warning) and options.ping_warning >= .3
    ):
        parser.error('--ping-warning must be finite and at least 0.3 m')
    root = tk.Tk()
    pilot = KeyboardPilot(root, options.ping_warning, options.current, options.turbidity)
    signal.signal(signal.SIGINT, lambda *_: root.after(0, pilot.close))
    signal.signal(signal.SIGTERM, lambda *_: root.after(0, pilot.close))
    root.mainloop()


if __name__ == '__main__':
    main()
