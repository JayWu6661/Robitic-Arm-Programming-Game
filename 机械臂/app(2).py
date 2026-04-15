from flask import Flask, render_template, request, jsonify
from flask_socketio import SocketIO, emit
import serial
try:
    import serial.tools.list_ports as serial_list_ports
except Exception:
    serial_list_ports = None
import time
import threading
import logging
import json
import os

SERIAL_CLASS = getattr(serial, 'Serial', None)
SERIAL_EXCEPTION = getattr(serial, 'SerialException', Exception)

# 关闭Werkzeug的详细日志
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__)
app.config['SECRET_KEY'] = 'secret!'

# 优化SocketIO配置以支持更稳定的连接
socketio = SocketIO(app, 
                    cors_allowed_origins="*",
                    async_mode='threading',
                    ping_timeout=60,
                    ping_interval=25,
                    logger=False,
                    engineio_logger=False,
                    max_http_buffer_size=1e6,
                    allow_unsafe_werkzeug=True,
                    manage_session=False)

ser = None
connected = False
read_thread = None
# PCA9685 CH4 default fixed wrist angle (0~180)
fixed_wrist_angle = 45
servo_pulse_min = 100
servo_pulse_max = 510

DEBUG_LOG_PATH = os.path.join(os.path.dirname(__file__), 'debug_log.json')


def _default_debug_log():
    return {
        'meta': {
            'version': 1,
            'created_at': time.strftime('%Y-%m-%d %H:%M:%S')
        },
        'params': {
            'home_j1': 90,
            'home_j2': 150,
            'home_j3': 160,
            'home_wrist': 45,
            'gripper_open': 70,
            'gripper_close': 100,
            'servo_min': servo_pulse_min,
            'servo_max': servo_pulse_max
        },
        'snapshots': [],
        'actions': []
    }


def _ensure_debug_log_file():
    if not os.path.exists(DEBUG_LOG_PATH):
        with open(DEBUG_LOG_PATH, 'w', encoding='utf-8') as f:
            json.dump(_default_debug_log(), f, ensure_ascii=False, indent=2)


def _read_debug_log():
    _ensure_debug_log_file()
    try:
        with open(DEBUG_LOG_PATH, 'r', encoding='utf-8') as f:
            return json.load(f)
    except Exception:
        data = _default_debug_log()
        with open(DEBUG_LOG_PATH, 'w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        return data


def _write_debug_log(data):
    with open(DEBUG_LOG_PATH, 'w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def find_arduino_port():
    """自动查找 Arduino 串口（适用于常见驱动）"""
    if serial_list_ports is None:
        print("串口模块不可用: 缺少 pyserial.list_ports")
        return None

    ports = serial_list_ports.comports()
    if not ports:
        print("系统未检测到任何串口设备")
        return None
    
    print("检测到的串口设备:")
    for port in ports:
        print(f"  - {port.device}: {port.description}")
    
    for port in ports:
        if 'Arduino' in port.description or 'CH340' in port.description or 'USB' in port.description:
            print(f"匹配到Arduino设备: {port.device}")
            return port.device
    
    # 如果没有特定匹配，返回第一个端口作为备选
    if ports:
        print(f"未找到标准Arduino描述，使用第一个端口: {ports[0].device}")
        return ports[0].device
    
    return None


def read_serial():
    """读取串口数据"""
    global ser, connected
    try:
        while connected and ser is not None:
            try:
                if ser.in_waiting:
                    response = ser.readline().decode('utf-8', errors='ignore').strip()
                    if response:
                        # 玩家模式下不转发 PASS_CM 距离调试行，避免刷屏。
                        if not response.startswith('PASS_CM '):
                            socketio.emit('serial_response', {'data': response})

                        # 解析结构化事件（Arduino固件上报）
                        if response == 'READY':
                            socketio.emit('device_ready', {})
                        elif response.startswith('BIN '):
                            parts = response.split()
                            if len(parts) >= 3:
                                try:
                                    bin_id = int(parts[1])
                                    state = int(parts[2])
                                    socketio.emit('bin_status', {'id': bin_id, 'state': state})
                                except Exception:
                                    pass
                        elif response.startswith('PASS_CM '):
                            parts = response.split(maxsplit=1)
                            cm_value = None
                            if len(parts) >= 2:
                                try:
                                    cm_value = float(parts[1].strip())
                                except Exception:
                                    cm_value = None
                            socketio.emit('pass_distance', {
                                'cm': cm_value,
                                'raw': response,
                                'time': time.strftime('%Y-%m-%d %H:%M:%S')
                            })
                        elif response.startswith('PASS '):
                            delta = 1
                            parts = response.split()
                            if len(parts) >= 2:
                                token = parts[1]
                                if token.startswith('+'):
                                    token = token[1:]
                                try:
                                    delta = int(token)
                                except Exception:
                                    delta = 1
                            socketio.emit('pass_event', {'delta': delta})
                        elif response == 'POSE_DONE':
                            socketio.emit('pose_done', {})
                        elif response.startswith('CALIB '):
                            parts = response.split()
                            if len(parts) >= 3:
                                try:
                                    pmin = int(parts[1])
                                    pmax = int(parts[2])
                                    socketio.emit('servo_calibration', {'pulse_min': pmin, 'pulse_max': pmax})
                                except Exception:
                                    pass
                        elif response.startswith('PULSE '):
                            socketio.emit('pulse_applied', {'line': response})
                        elif response.startswith('ERR'):
                            socketio.emit('device_error', {'message': response})
                time.sleep(0.05)  # 减少CPU占用
            except Exception as e:
                print(f"读取串口错误: {e}")
                connected = False
                socketio.emit('connection_status', {'status': 'disconnected'})
                break
    finally:
        print("读取串口线程已结束")


@socketio.on('connect')
def handle_connect():
    print('客户端WebSocket已连接')
    _ensure_debug_log_file()
    socketio.emit('wrist_config', {'wrist': fixed_wrist_angle})
    socketio.emit('servo_calibration', {'pulse_min': servo_pulse_min, 'pulse_max': servo_pulse_max})
    # 只在这里报告串口连接状态
    if connected:
        socketio.emit('connection_status', {'status': 'connected'})
    else:
        socketio.emit('connection_status', {'status': 'disconnected'})


@socketio.on('disconnect')
def handle_disconnect():
    print('客户端已断开')


@socketio.on('connect_serial')
def handle_connect_serial(data):
    global ser, connected, read_thread
    try:
        # 如果已经连接，直接返回
        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            socketio.emit('connection_status', {'status': 'connected', 'port': ser.port})
            return
        
        port = data.get('port', None)
        if port is None:
            port = find_arduino_port()
            if port is None:
                error_msg = '未找到 Arduino 设备或串口模块不可用，请检查：\n1. Arduino是否连接到电脑\n2. 驱动是否已安装\n3. 已安装 pyserial（pip install pyserial）\n4. 使用串口监视器查看可用端口'
                print(f"连接失败: {error_msg}")
                socketio.emit('connection_status', {'status': 'error', 'message': error_msg})
                return
            print(f"自动发现Arduino端口: {port}")
        
        print(f"尝试连接到串口: {port}")
        if SERIAL_CLASS is None:
            error_msg = "串口模块异常：当前导入的 serial 不包含 Serial。请安装/修复 pyserial（pip install -U pyserial）。"
            print(f"连接失败: {error_msg}")
            socketio.emit('connection_status', {'status': 'error', 'message': error_msg})
            return
        try:
            ser = SERIAL_CLASS(port, 9600, timeout=1)
        except SERIAL_EXCEPTION as e:
            error_msg = f"无法打开串口 {port}。错误: {str(e)}"
            print(f"连接失败: {error_msg}")
            socketio.emit('connection_status', {'status': 'error', 'message': error_msg})
            return
            
        time.sleep(2)  # 等待 Arduino 复位
        connected = True
        print(f"串口已打开，等待Arduino响应...")
        
        # 清空串口缓冲
        try:
            ser.reset_input_buffer()
        except:
            pass
        
        # 启动读取串口的线程（如果还没有启动）
        if read_thread is None or not read_thread.is_alive():
            read_thread = threading.Thread(target=read_serial, daemon=True)
            read_thread.start()
        
        socketio.emit('connection_status', {'status': 'connected', 'port': port})
        print(f"✓ 已连接到串口: {port}")
    except Exception as e:
        print(f"连接异常: {e}")
        socketio.emit('connection_status', {'status': 'error', 'message': f"连接异常: {str(e)}"})


@socketio.on('disconnect_serial')
def handle_disconnect_serial():
    global ser, connected
    try:
        if ser is not None and ser.is_open:
            ser.close()
        connected = False
        socketio.emit('connection_status', {'status': 'disconnected'})
        print("串口已关闭")
    except Exception as e:
        print(f"关闭串口错误: {e}")


@socketio.on('send_angle')
def handle_send_angle(data):
    global ser, connected
    try:
        angle = data.get('angle', 0)
        # 验证角度范围
        if not isinstance(angle, (int, float)):
            print(f"无效的角度值: {angle}")
            return
        
        angle = max(0, min(180, int(angle)))  # 限制在0-180范围
        
        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            ser.write((f"ANGLE {angle}\n").encode('utf-8'))
            print(f"发送角度: {angle}°")
        elif not connected:
            print(f"未连接Arduino，无法发送角度: {angle}")
    except Exception as e:
        print(f"发送角度错误: {e}")


@socketio.on('send_pose')
def handle_send_pose(data):
    """发送三关节+夹爪姿态到Arduino。

    data:
      angles: [a1, a2, a3]  -> 对应腰、肩、肘
      gripper: 0(开) / 1(合)
            gripper_angle: 可选，0~180（若提供则优先使用角度）
      speed_ms: 0~20000
      wrist: 可选，腕部角度（默认使用fixed_wrist_angle）
    """
    global ser, connected, fixed_wrist_angle
    try:
        angles = data.get('angles', None)
        gripper = data.get('gripper', 0)
        gripper_angle = data.get('gripper_angle', None)
        speed_ms = data.get('speed_ms', 800)
        wrist = data.get('wrist', fixed_wrist_angle)

        if not isinstance(angles, (list, tuple)) or len(angles) != 3:
            print(f"无效angles: {angles}")
            return

        a1, a2, a3 = angles
        if not all(isinstance(a, (int, float)) for a in (a1, a2, a3)):
            print(f"无效角度: {angles}")
            return

        a1 = max(0, min(180, int(a1)))
        a2 = max(0, min(180, int(a2)))
        a3 = max(0, min(180, int(a3)))
        gripper = 0 if int(gripper) == 0 else 1
        if gripper_angle is not None:
            gripper_angle = max(0, min(180, int(gripper_angle)))
        speed_ms = max(0, min(20000, int(speed_ms)))
        wrist = max(0, min(180, int(wrist)))

        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            if gripper_angle is None:
                cmd = f"POSE {a1} {a2} {a3} {gripper} {speed_ms} {wrist}\n"
            else:
                cmd = f"POSE {a1} {a2} {a3} {gripper} {speed_ms} {wrist} {gripper_angle}\n"
            ser.write(cmd.encode('utf-8'))
            print(f"发送POSE: {cmd.strip()}")
        else:
            print(f"未连接Arduino，无法发送POSE: {angles}")
    except Exception as e:
        print(f"发送POSE错误: {e}")


@socketio.on('set_fixed_wrist')
def handle_set_fixed_wrist(data):
    """设置固定腕部角度并立即同步到Arduino。"""
    global ser, connected, fixed_wrist_angle
    try:
        wrist = data.get('wrist', fixed_wrist_angle)
        wrist = max(0, min(180, int(wrist)))
        fixed_wrist_angle = wrist

        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            cmd = f"SETWRIST {wrist}\n"
            ser.write(cmd.encode('utf-8'))
            print(f"设置固定腕部角度: {wrist}")

        socketio.emit('wrist_config', {'wrist': fixed_wrist_angle})
    except Exception as e:
        print(f"设置固定腕部角度错误: {e}")


@socketio.on('set_servo_calibration')
def handle_set_servo_calibration(data):
    """设置角度转脉宽映射参数（SERVOMIN/SERVOMAX）。"""
    global ser, connected, servo_pulse_min, servo_pulse_max
    try:
        pulse_min = int(data.get('pulse_min', servo_pulse_min))
        pulse_max = int(data.get('pulse_max', servo_pulse_max))
        pulse_min = max(50, min(1000, pulse_min))
        pulse_max = max(50, min(1000, pulse_max))
        if pulse_max <= pulse_min:
            socketio.emit('device_error', {'message': 'ERR CALIB_RANGE'})
            return

        servo_pulse_min = pulse_min
        servo_pulse_max = pulse_max

        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            cmd = f"CALIB {servo_pulse_min} {servo_pulse_max}\n"
            ser.write(cmd.encode('utf-8'))
            print(f"设置CALIB: {servo_pulse_min}, {servo_pulse_max}")

        socketio.emit('servo_calibration', {'pulse_min': servo_pulse_min, 'pulse_max': servo_pulse_max})
    except Exception as e:
        print(f"设置CALIB错误: {e}")


@socketio.on('send_raw_pulse')
def handle_send_raw_pulse(data):
    """直接发送PCA9685脉宽计数用于校准。"""
    global ser, connected
    try:
        channel = int(data.get('channel', 0))
        pulse = int(data.get('pulse', 300))
        channel = max(0, min(15, channel))
        pulse = max(0, min(4095, pulse))

        if connected and ser is not None and hasattr(ser, 'is_open') and ser.is_open:
            cmd = f"PULSE {channel} {pulse}\n"
            ser.write(cmd.encode('utf-8'))
            print(f"发送PULSE: {cmd.strip()}")
        else:
            print("未连接Arduino，无法发送PULSE")
    except Exception as e:
        print(f"发送PULSE错误: {e}")


@socketio.on('get_debug_log')
def handle_get_debug_log():
    try:
        data = _read_debug_log()
        socketio.emit('debug_log_loaded', data)
    except Exception as e:
        print(f"读取调试日志错误: {e}")
        socketio.emit('device_error', {'message': f'ERR DEBUG_LOG_READ: {e}'})


@socketio.on('save_debug_snapshot')
def handle_save_debug_snapshot(data):
    try:
        log_data = _read_debug_log()
        snapshot = {
            'time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'servo_min': int(data.get('servo_min', log_data['params'].get('servo_min', servo_pulse_min))),
            'servo_max': int(data.get('servo_max', log_data['params'].get('servo_max', servo_pulse_max))),
            'home_j1': int(data.get('home_j1', log_data['params'].get('home_j1', 90))),
            'home_j2': int(data.get('home_j2', log_data['params'].get('home_j2', 90))),
            'home_j3': int(data.get('home_j3', log_data['params'].get('home_j3', 90))),
            'home_wrist': int(data.get('home_wrist', log_data['params'].get('home_wrist', 90))),
            'gripper_open': int(data.get('gripper_open', log_data['params'].get('gripper_open', 20))),
            'gripper_close': int(data.get('gripper_close', log_data['params'].get('gripper_close', 90)))
        }
        log_data['params'] = {
            'home_j1': snapshot['home_j1'],
            'home_j2': snapshot['home_j2'],
            'home_j3': snapshot['home_j3'],
            'home_wrist': snapshot['home_wrist'],
            'gripper_open': snapshot['gripper_open'],
            'gripper_close': snapshot['gripper_close'],
            'servo_min': snapshot['servo_min'],
            'servo_max': snapshot['servo_max']
        }
        log_data['snapshots'].append(snapshot)
        _write_debug_log(log_data)
        socketio.emit('debug_log_saved', {'type': 'snapshot', 'path': DEBUG_LOG_PATH})
    except Exception as e:
        print(f"保存参数快照错误: {e}")
        socketio.emit('device_error', {'message': f'ERR DEBUG_SNAPSHOT_SAVE: {e}'})


@socketio.on('save_debug_action')
def handle_save_debug_action(data):
    try:
        log_data = _read_debug_log()
        action_text = str(data.get('action', '')).strip()
        if not action_text:
            return
        log_data['actions'].append({
            'time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'action': action_text
        })
        _write_debug_log(log_data)
        socketio.emit('debug_log_saved', {'type': 'action', 'path': DEBUG_LOG_PATH})
    except Exception as e:
        print(f"保存调试动作错误: {e}")
        socketio.emit('device_error', {'message': f'ERR DEBUG_ACTION_SAVE: {e}'})


@socketio.on('clear_debug_log')
def handle_clear_debug_log():
    try:
        data = _default_debug_log()
        data['params']['servo_min'] = servo_pulse_min
        data['params']['servo_max'] = servo_pulse_max
        _write_debug_log(data)
        socketio.emit('debug_log_cleared', {'path': DEBUG_LOG_PATH})
    except Exception as e:
        print(f"清空调试日志错误: {e}")
        socketio.emit('device_error', {'message': f'ERR DEBUG_CLEAR: {e}'})


@socketio.on('emergency_stop')
def handle_emergency_stop():
    global ser, connected
    try:
        if connected and ser is not None:
            ser.write(("STOP\n").encode('utf-8'))
            print("紧急停止命令已发送")
    except Exception as e:
        print(f"紧急停止错误: {e}")


@app.route('/')
def index():
    return render_template('index.html')


@app.route('/game')
def game():
    return render_template('game.html')


@app.route('/api/ports')
def get_ports():
    """获取可用的串口列表（用于调试）"""
    if serial_list_ports is None:
        return jsonify([])
    ports = serial_list_ports.comports()
    port_list = []
    for port in ports:
        port_list.append({
            'device': port.device,
            'description': port.description,
            'hwid': port.hwid
        })
    return jsonify(port_list)


if __name__ == '__main__':
    print('机械臂控制系统启动中...')
    print('访问 http://localhost:5000 打开网页界面')
    print('或运行 robot_gui.py 使用桌面应用')
    print('按 Ctrl+C 停止服务')
    try:
        socketio.run(app, 
                     host='0.0.0.0', 
                     port=5000, 
                     debug=False,
                     use_reloader=False,
                     allow_unsafe_werkzeug=True)
    except KeyboardInterrupt:
        print('\n服务已停止')