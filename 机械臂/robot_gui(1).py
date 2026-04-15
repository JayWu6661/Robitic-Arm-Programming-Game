import sys
import json
import time
import threading
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QPushButton, QLabel, QTextEdit, 
                             QStatusBar, QMessageBox)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QObject
from PyQt5.QtGui import QPainter, QBrush, QPen, QColor, QFont
from PyQt5.QtNetwork import QTcpSocket
from PyQt5.QtCore import QEvent
import socketio

# SocketIO 客户端
sio = socketio.Client()


class MotorControl(QWidget):
    """马达控制可视化窗口"""
    
    def __init__(self):
        super().__init__()
        self.angle = 0
        self.isDragging = False
        self.setCursor(Qt.OpenHandCursor)
        self.setMinimumSize(300, 300)
        self.setStyleSheet("background-color: #f5f5f5;")
    
    def mousePressEvent(self, event):
        """鼠标按下事件"""
        if event.button() == Qt.LeftButton:
            self.isDragging = True
            self.setCursor(Qt.ClosedHandCursor)
            self.updateAngleFromMouse(event.x(), event.y())
    
    def mouseMoveEvent(self, event):
        """鼠标移动事件"""
        if self.isDragging:
            self.updateAngleFromMouse(event.x(), event.y())
    
    def mouseReleaseEvent(self, event):
        """鼠标释放事件"""
        if event.button() == Qt.LeftButton:
            self.isDragging = False
            self.setCursor(Qt.OpenHandCursor)
    
    def updateAngleFromMouse(self, x, y):
        """从鼠标位置计算角度"""
        centerX = self.width() / 2
        centerY = self.height() / 2
        
        # 计算与中心点的相对位置
        dx = x - centerX
        dy = -(y - centerY)  # Y轴反向，使右键为正角度
        
        import math
        angle = math.atan2(dx, dy) * 180 / math.pi
        
        # 确保角度在0-360之间
        if angle < 0:
            angle += 360
        
        # 限制在0-180度
        angle = max(0, min(180, angle))
        
        if abs(angle - self.angle) > 1:
            self.angle = round(angle)
            self.update()  # 触发重绘
            
            # 发送到Arduino
            try:
                sio.emit('send_angle', {'angle': self.angle})
            except:
                pass
    
    def setAngle(self, angle):
        """设置角度（从Arduino接收）"""
        self.angle = angle
        self.update()
    
    def paintEvent(self, event):
        """绘制马达可视化"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        
        centerX = self.width() / 2
        centerY = self.height() / 2
        
        # 绘制背景圆
        painter.setBrush(QBrush(QColor(240, 240, 240)))
        painter.setPen(QPen(QColor(200, 200, 200), 2))
        painter.drawEllipse(int(centerX - 120), int(centerY - 120), 240, 240)
        
        # 绘制基座
        painter.setBrush(QBrush(QColor(51, 51, 51)))
        painter.setPen(Qt.NoPen)
        painter.drawRect(int(centerX - 75), int(centerY + 60), 150, 50)
        
        # 保存当前状态并移动到中心
        painter.save()
        painter.translate(centerX, centerY + 60)
        painter.rotate(self.angle)
        
        # 绘制马达臂
        painter.setBrush(QBrush(QColor(102, 102, 102)))
        painter.drawRect(-5, -150, 10, 150)
        
        # 绘制臂头
        painter.setBrush(QBrush(QColor(255, 152, 0)))
        painter.drawRect(-15, -160, 30, 20)
        
        painter.restore()
        
        # 绘制中心点
        painter.setBrush(QBrush(QColor(255, 0, 0)))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(int(centerX - 5), int(centerY - 5), 10, 10)
        
        # 绘制角度刻度
        painter.setPen(QPen(QColor(100, 100, 100), 1))
        for i in range(0, 181, 30):
            angle_rad = (i - 90) * 3.14159 / 180
            x1 = centerX + 120 * __import__('math').cos(angle_rad)
            y1 = centerY + 120 * __import__('math').sin(angle_rad)
            x2 = centerX + 130 * __import__('math').cos(angle_rad)
            y2 = centerY + 130 * __import__('math').sin(angle_rad)
            painter.drawLine(int(x1), int(y1), int(x2), int(y2))


class RobotArmGUI(QMainWindow):
    """机械臂控制主窗口"""
    
    status_changed = pyqtSignal(str)
    angle_received = pyqtSignal(int)
    serial_data = pyqtSignal(str)
    
    def __init__(self):
        super().__init__()
        self.connected = False
        self.setupSocketIO()
        self.initUI()
        
        # 启动SocketIO连接线程
        self.connect_thread = threading.Thread(target=self.connect_to_server, daemon=True)
        self.connect_thread.start()
        
        # 定期检查连接状态
        self.check_timer = QTimer()
        self.check_timer.timeout.connect(self.check_connection)
        self.check_timer.start(2000)  # 每2秒检查一次
    
    def initUI(self):
        """初始化UI"""
        self.setWindowTitle('机械臂控制系统')
        self.setGeometry(100, 100, 800, 700)
        
        # 主布局
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout()
        
        # 上部：标题和连接状态
        top_layout = QHBoxLayout()
        title = QLabel('机械臂控制界面')
        title_font = QFont()
        title_font.setPointSize(16)
        title_font.setBold(True)
        title.setFont(title_font)
        
        self.status_label = QLabel('未连接 ●')
        self.status_label.setStyleSheet('color: red; font-weight: bold;')
        self.port_label = QLabel('')
        
        top_layout.addWidget(title)
        top_layout.addStretch()
        top_layout.addWidget(self.status_label)
        top_layout.addWidget(self.port_label)
        main_layout.addLayout(top_layout)
        
        # 中部：控制按钮
        button_layout = QHBoxLayout()
        
        self.connect_btn = QPushButton('连接设备')
        self.connect_btn.clicked.connect(self.connect_device)
        self.connect_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                font-weight: bold;
                padding: 8px;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
            QPushButton:pressed {
                background-color: #3d8b40;
            }
        """)
        
        self.disconnect_btn = QPushButton('断开连接')
        self.disconnect_btn.clicked.connect(self.disconnect_device)
        self.disconnect_btn.setEnabled(False)
        self.disconnect_btn.setStyleSheet("""
            QPushButton {
                background-color: #f44336;
                color: white;
                font-weight: bold;
                padding: 8px;
                border-radius: 4px;
            }
            QPushButton:hover:enabled {
                background-color: #da190b;
            }
            QPushButton:pressed {
                background-color: #c6120a;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        
        self.emergency_btn = QPushButton('紧急停止')
        self.emergency_btn.clicked.connect(self.emergency_stop)
        self.emergency_btn.setEnabled(False)
        self.emergency_btn.setStyleSheet("""
            QPushButton {
                background-color: #ff9800;
                color: white;
                font-weight: bold;
                padding: 8px;
                border-radius: 4px;
            }
            QPushButton:hover:enabled {
                background-color: #e68900;
            }
            QPushButton:pressed {
                background-color: #cc7700;
            }
            QPushButton:disabled {
                background-color: #cccccc;
            }
        """)
        
        button_layout.addWidget(self.connect_btn)
        button_layout.addWidget(self.disconnect_btn)
        button_layout.addWidget(self.emergency_btn)
        button_layout.addStretch()
        main_layout.addLayout(button_layout)
        
        # 中部：马达可视化和角度显示
        motor_layout = QHBoxLayout()
        
        # 左侧：马达可视化
        self.motor_widget = MotorControl()
        motor_layout.addWidget(self.motor_widget)
        
        # 右侧：角度信息
        info_layout = QVBoxLayout()
        angle_title = QLabel('当前角度')
        angle_title.setFont(QFont('Arial', 14, QFont.Bold))
        
        self.angle_display = QLabel('0°')
        angle_font = QFont('Arial', 48, QFont.Bold)
        self.angle_display.setFont(angle_font)
        self.angle_display.setStyleSheet('color: #4CAF50; text-align: center;')
        
        info_layout.addWidget(angle_title)
        info_layout.addWidget(self.angle_display)
        info_layout.addStretch()
        
        motor_layout.addLayout(info_layout)
        main_layout.addLayout(motor_layout)
        
        # 下部：日志显示
        log_label = QLabel('系统日志')
        log_label.setFont(QFont('Arial', 10, QFont.Bold))
        main_layout.addWidget(log_label)
        
        self.log_display = QTextEdit()
        self.log_display.setReadOnly(True)
        self.log_display.setMaximumHeight(150)
        self.log_display.setStyleSheet("""
            QTextEdit {
                background-color: #f8f8f8;
                border: 1px solid #ddd;
                border-radius: 4px;
                font-family: Courier;
                font-size: 9pt;
            }
        """)
        main_layout.addWidget(self.log_display)
        
        main_widget.setLayout(main_layout)
        
        # 状态栏
        self.statusBar().showMessage('系统就绪')
        
        # 连接信号
        self.status_changed.connect(self.on_status_changed)
        self.angle_received.connect(self.on_angle_received)
        self.serial_data.connect(self.on_serial_data)
    
    def setupSocketIO(self):
        """设置SocketIO事件"""
        
        @sio.event
        def connect():
            print('SocketIO 已连接')
            self.log('✓ SocketIO连接成功')
        
        @sio.event
        def disconnect():
            print('SocketIO 已断开')
            self.log('✗ SocketIO连接已断开')
            self.status_changed.emit('disconnected')
        
        @sio.on('connection_status')
        def on_connection_status(data):
            print(f'收到连接状态: {data}')
            if data['status'] == 'connected':
                self.status_changed.emit('connected')
                self.log(f"✓ Arduino已连接 (端口: {data.get('port', '未知')})")
            elif data['status'] == 'disconnected':
                self.status_changed.emit('disconnected')
                self.log('✗ Arduino已断开')
            elif data['status'] == 'error':
                self.status_changed.emit('error')
                self.log(f"✗ 错误: {data.get('message', '未知错误')}")
        
        @sio.on('serial_response')
        def on_serial_response(data):
            if data and 'data' in data:
                self.serial_data.emit(data['data'])
    
    def connect_to_server(self):
        """连接到Flask服务器"""
        max_retries = 10
        retry_count = 0
        
        while retry_count < max_retries:
            try:
                if not sio.connected:
                    print('正在连接到服务器...')
                    self.log('正在连接到服务器...')
                    sio.connect('http://localhost:5000', 
                               transports=['websocket'],
                               wait_timeout=5)
                    print('✓ 已连接到服务器')
                    self.log('✓ 已连接到服务器')
                    break
            except Exception as e:
                retry_count += 1
                print(f'连接失败 ({retry_count}/{max_retries}): {e}')
                if retry_count < max_retries:
                    time.sleep(2)  # 等待2秒后重试
                else:
                    self.log(f'✗ 无法连接到服务器: {str(e)}')
                    self.status_changed.emit('error')
    
    def check_connection(self):
        """检查并维持连接"""
        if not sio.connected:
            if not self.connect_thread.is_alive():
                self.connect_thread = threading.Thread(target=self.connect_to_server, daemon=True)
                self.connect_thread.start()
    
    def connect_device(self):
        """连接Arduino设备"""
        if sio.connected:
            try:
                sio.emit('connect_serial', {})
                self.log('正在连接Arduino...')
            except Exception as e:
                self.log(f'✗ 发送连接命令失败: {str(e)}')
        else:
            QMessageBox.warning(self, '警告', '服务器未连接,请稍候...')
    
    def disconnect_device(self):
        """断开Arduino设备"""
        try:
            sio.emit('disconnect_serial')
            self.log('已断开Arduino连接')
        except Exception as e:
            self.log(f'✗ 断开连接失败: {str(e)}')
    
    def emergency_stop(self):
        """紧急停止"""
        try:
            sio.emit('emergency_stop')
            self.motor_widget.setAngle(0)
            self.angle_display.setText('0°')
            self.log('⚠ 紧急停止')
        except Exception as e:
            self.log(f'✗ 紧急停止失败: {str(e)}')
    
    def on_status_changed(self, status):
        """状态改变处理"""
        if status == 'connected':
            self.status_label.setText('已连接 ●')
            self.status_label.setStyleSheet('color: green; font-weight: bold;')
            self.connect_btn.setEnabled(False)
            self.disconnect_btn.setEnabled(True)
            self.emergency_btn.setEnabled(True)
            self.statusBar().showMessage('Arduino已连接')
        elif status == 'disconnected':
            self.status_label.setText('未连接 ●')
            self.status_label.setStyleSheet('color: red; font-weight: bold;')
            self.connect_btn.setEnabled(True)
            self.disconnect_btn.setEnabled(False)
            self.emergency_btn.setEnabled(False)
            self.port_label.setText('')
            self.statusBar().showMessage('Arduino未连接')
        elif status == 'error':
            self.status_label.setText('错误 ●')
            self.status_label.setStyleSheet('color: orange; font-weight: bold;')
            self.connect_btn.setEnabled(True)
            self.disconnect_btn.setEnabled(False)
            self.emergency_btn.setEnabled(False)
            self.statusBar().showMessage('连接出错')
    
    def on_angle_received(self, angle):
        """接收到角度"""
        self.motor_widget.setAngle(angle)
        self.angle_display.setText(f'{angle}°')
    
    def on_serial_data(self, data):
        """接收到串口数据"""
        self.log(f'[Arduino] {data}')
        # 尝试解析角度数据
        try:
            if data.isdigit():
                angle = int(data)
                if 0 <= angle <= 180:
                    self.angle_received.emit(angle)
        except:
            pass
    
    def log(self, message):
        """添加日志"""
        from datetime import datetime
        timestamp = datetime.now().strftime('%H:%M:%S')
        self.log_display.append(f'[{timestamp}] {message}')
        # 自动滚动到底部
        scrollbar = self.log_display.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())


def main():
    app = QApplication(sys.argv)
    window = RobotArmGUI()
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
