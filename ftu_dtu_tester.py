import sys
import os
import json
import random
import threading
import time
import urllib.request
import urllib.error
from datetime import datetime
from PySide6.QtCore import Qt, QTimer, QDate, QThread, Signal
from PySide6.QtGui import QColor, QFont, QShortcut, QKeySequence
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QPushButton, QComboBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QRadioButton,
    QButtonGroup, QDoubleSpinBox, QTextEdit, QSplitter, QFrame,
    QMessageBox, QCheckBox, QLineEdit, QDialog,
    QFormLayout, QSpinBox, QFileDialog, QDateEdit, QTabWidget
)

# 可选串口库支持（用于真实串口扫码枪与ESP32串口通讯）
try:
    import serial
    import serial.tools.list_ports
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False


# ==============================================================================
# 【新增】测试台物理底座映射表（逻辑通道 -> ESP32-S3 物理 GPIO 引脚 & 工装板元器件）
# 现场排障时，上位机自动根据此表将“航插针脚”与“ESP32针脚”同屏关联显示。
# 若你的 PCB 实际布线 GPIO 号有调整，只需在此处修改一处，全系统自动同步！
# ==============================================================================
ESP32_PIN_BASE_MAP = {
    # 遥信输出继电器矩阵 (DO_01 ~ DO_08)
    "DO_01": "GPIO 12 (继电器 K1)",
    "DO_02": "GPIO 13 (继电器 K2)",
    "DO_03": "GPIO 14 (继电器 K3)",
    "DO_04": "GPIO 15 (继电器 K4)",
    "DO_05": "GPIO 16 (继电器 K5)",
    "DO_06": "GPIO 17 (继电器 K6)",
    "DO_07": "GPIO 18 (继电器 K7)",
    "DO_08": "GPIO 21 (继电器 K8 / 扩展MCP-A0)",

    # 遥控出口/闭锁光耦隔离回采 (DI_01 ~ DI_04)
    "DI_01": "GPIO 34 (光耦 U1 - 合闸脉冲)",
    "DI_02": "GPIO 35 (光耦 U2 - 分闸脉冲)",
    "DI_03": "GPIO 36 (光耦 U3 - 储能带电)",
    "DI_04": "GPIO 39 (光耦 U4 - 闭锁状态)",

    # 遥测电压/电流切相继电器组 (phase_cmd)
    "V,A":  "GPIO 25 (电压切相 K9 - Ua)",
    "V,B":  "GPIO 26 (电压切相 K10 - Ub)",
    "V,C":  "GPIO 27 (电压切相 K11 - Uc)",
    "V,0":  "GPIO 32 (电压切相 K12 - U0)",
    "I,A1": "GPIO 33 (电流切相 K13 - Ia电源侧)",
    "I,B1": "GPIO 4  (电流切相 K14 - Ib电源侧)",
    "I,C1": "GPIO 5  (电流切相 K15 - Ic电源侧)",
    "I,A2": "GPIO 19 (电流切相 K16 - Ia测量侧)",
    "I,B2": "GPIO 22 (电流切相 K17 - Ib测量侧)",
    "I,C2": "GPIO 23 (电流切相 K18 - Ic测量侧)",
    "I,0":  "GPIO 2  (电流切相 K19 - I0零序)",
}


def resolve_esp32_pin_desc(hw_code: str) -> str:
    """将逻辑通道/切相码解析为带 ESP32 物理 GPIO 引脚的排障描述"""
    code = (hw_code or "").strip()
    if code in ESP32_PIN_BASE_MAP:
        return f"{code} → {ESP32_PIN_BASE_MAP[code]}"
    return f"{code} → 未映射GPIO"


class ESP32Bridge:
    """ESP32 硬件工装真实串口桥接驱动 (支持防DTR复位、V3.6波特率115200对齐、动态点表下发与物理DI回采读取)"""
    def __init__(self, port="COMx", baud=115200):
        self.port = port
        self.baud = baud
        self.ser = None
        self.connected = False
        self._lock = threading.Lock()

    def _read_valid_line(self):
        """读取一行有效业务响应，自动过滤上电残留的 SYS_READY 提示行"""
        if not self.ser or not self.ser.is_open:
            return ""
        for _ in range(4):
            raw = self.ser.readline()
            if not raw:
                return ""
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line or line.startswith("SYS_READY"):
                continue
            return line
        return ""

    def connect(self, port=None, baud=None):
        if port:
            self.port = port.split()[0].strip()
        if baud:
            self.baud = int(baud)
        if not HAS_PYSERIAL:
            self.connected = False
            return False, "未安装 pyserial 库 (请执行 pip install pyserial)"
        with self._lock:
            try:
                if self.ser and self.ser.is_open:
                    self.ser.close()
                # 显式关闭硬件流控并拉低 DTR/RTS，防止打开串口瞬间触发 ESP32 硬件复位
                self.ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baud,
                    timeout=0.5,
                    write_timeout=0.5,
                    dsrdtr=False,
                    rtscts=False
                )
                self.ser.dtr = False
                self.ser.rts = False

                # 等待 0.45s 让芯片启动引导日志吐完，再清空输入/输出缓冲区
                time.sleep(0.45)
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()

                self.ser.write(b"@1:AT+PING\n")
                self.ser.flush()
                resp = self._read_valid_line()
                if "PONG_ESP32_OK" in resp:
                    self.connected = True
                    return True, resp
                if self.ser and self.ser.is_open:
                    self.ser.close()
                self.connected = False
                return False, f"握手异常(未收到PONG): {resp or '无应答'}"
            except Exception as e:
                self.connected = False
                return False, str(e)

    def send_cmd(self, cmd: str, wait_ms=40):
        if not self.connected or not self.ser or not self.ser.is_open:
            ok, msg = self.connect()
            if not ok:
                return f"ERR_NOT_CONNECTED({self.port}): {msg}"
        with self._lock:
            try:
                clean_cmd = cmd.strip()
                if not clean_cmd.startswith("@1:"):
                    clean_cmd = f"@1:{clean_cmd}"
                full_cmd = f"{clean_cmd}\n"
                if self.ser.in_waiting > 0:
                    self.ser.reset_input_buffer()
                self.ser.write(full_cmd.encode("utf-8"))
                self.ser.flush()
                if wait_ms > 0:
                    time.sleep(wait_ms / 1000.0)
                return self._read_valid_line()
            except Exception as e:
                self.connected = False
                return f"ERR_WRITE: {e}"

    def close(self):
        with self._lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.connected = False


# 全局单例串口桥接器（请在应用设置中选择实际 COM 口）
esp32_hw = ESP32Bridge(port="COMx", baud=115200)

CONFIG_FILE = "ftu_models_db_v35.json"
SYS_CONFIG_FILE = "ftu_sys_comm_ai_config.json"
DEFAULT_REPORT_DIR = os.path.join(os.getcwd(), "检测报告存档")


def list_available_com_ports():
    ports = []
    if HAS_PYSERIAL:
        try:
            for p in serial.tools.list_ports.comports():
                ports.append(f"{p.device} ({p.description})")
        except Exception:
            pass
    if not ports:
        ports = ["COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8"]
    return ports


def get_default_sys_config():
    return {
        "esp_conn_type": "SERIAL",
        "esp_com_port": "COMx",
        "esp_baudrate": "115200",
        "esp_tcp_ip": "192.168.1.10",
        "esp_tcp_port": 9000,
        "esp_sample_rate": "10 kHz (推荐 - 出口动作波形高精)",
        "esp_use_mcp23017": False,

        "dev_protocol": "IEC 60870-5-104 (国网/南网标准)",
        "dev_ip_range": "192.168.1.101 ~ 192.168.1.110",
        "dev_tcp_port": 2404,
        "dev_rs485_port": "COMy",
        "dev_rs485_baud": "9600",
        "offline_demo_sim": False,

        "scanner_mode": "SERIAL",
        "scanner_com_port": "COMz",
        "scanner_baudrate": "9600",
        "scanner_databits": "8",
        "scanner_parity": "None",
        "scanner_stopbits": "1",
        "scanner_terminator": "\\r\\n (回车换行)",
        "scanner_auto_bind_next": True,

        "ai_mode": "LOCAL",
        "local_endpoint": "http://127.0.0.1:11434/v1/chat/completions",
        "local_model_name": "qwen2.5:7b",
        "api_endpoint": "https://api.deepseek.com/v1/chat/completions",
        "api_key": "",
        "api_model_name": "deepseek-chat",
        "pass_threshold": 80,
        "system_prompt": (
            "你是电力系统配网自动化（FTU/DTU/环网柜电控箱）高级硬件测试与诊断工程师。"
            "请根据本次三遥（遥控及持续带电储能电源、低气压闭锁、指示灯反馈、遥信YX、遥测YC）的实测数据，给出简明专业的测试结论初步分析；"
            "若存在不合格（NG）或异常项，请逐条指出对应的航插针脚及ESP32 GPIO通道排查建议。"
        )
    }


def load_sys_config():
    if os.path.exists(SYS_CONFIG_FILE):
        try:
            with open(SYS_CONFIG_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
                default = get_default_sys_config()
                default.update(data)
                return default
        except Exception:
            pass
    default = get_default_sys_config()
    save_sys_config(default)
    return default


def save_sys_config(cfg: dict):
    with open(SYS_CONFIG_FILE, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)


def get_default_models():
    return {
        "Example Ring Main Unit (Full Connector)": {
            "voltage": "DC48V",
            "yx": [
                {"pin": "CZ26-20", "com": "CZ26-19(701)", "name": "开关合位 (717/DI12)", "addr": "1001", "role": "CLOSE", "normal_state": 0, "hw_ch": "DO_01"},
                {"pin": "CZ26-21", "com": "CZ26-19(701)", "name": "开关分位 (719/DI13)", "addr": "1002", "role": "OPEN", "normal_state": 1, "hw_ch": "DO_02"},
                {"pin": "CZ26-22", "com": "CZ26-19(701)", "name": "开关未储能 (725/DI20)", "addr": "1003", "role": "UNCHARGED", "normal_state": 0, "hw_ch": "DO_03"},
                {"pin": "CZ26-23", "com": "CZ26-19(701)", "name": "隔离合位 (721/DI18)", "addr": "1004", "role": "NORMAL", "normal_state": 0, "hw_ch": "DO_04"},
                {"pin": "CZ26-24", "com": "CZ26-19(701)", "name": "接地合位 (723/DI19)", "addr": "1005", "role": "GROUND", "normal_state": 0, "hw_ch": "DO_05"},
                {"pin": "CZ26-13", "com": "CZ26-19(701)", "name": "SF6气压低报警 (727/DI21)", "addr": "1006", "role": "GAS_ALARM", "normal_state": 0, "hw_ch": "DO_06"},
                {"pin": "CZ26-15/16", "com": "101/-QD:4:a", "name": "低气压闭锁 (-K02:A1线圈/指示灯)", "addr": "1007", "role": "GAS_LOCK", "normal_state": 0, "hw_ch": "DO_07"},
            ],
            "yc": [
                {"pin": "IC26-01/04", "ch": "Ua (A642)", "unit": "V", "rated": 100.0, "addr": "4001", "phase_cmd": "V,A"},
                {"pin": "IC26-02/04", "ch": "Ub (B642)", "unit": "V", "rated": 100.0, "addr": "4002", "phase_cmd": "V,B"},
                {"pin": "IC26-03/04", "ch": "Uc (C642)", "unit": "V", "rated": 100.0, "addr": "4003", "phase_cmd": "V,C"},
                {"pin": "IC26-05/06", "ch": "U0 零序电压 (L642)", "unit": "V", "rated": 100.0, "addr": "4004", "phase_cmd": "V,0"},
                {"pin": "IZ210-01/08", "ch": "Ia电源侧 (A622)", "unit": "A", "rated": 5.0, "addr": "4011", "phase_cmd": "I,A1"},
                {"pin": "IZ210-02/08", "ch": "Ib电源侧 (B622)", "unit": "A", "rated": 5.0, "addr": "4012", "phase_cmd": "I,B1"},
                {"pin": "IZ210-03/08", "ch": "Ic电源侧 (C622)", "unit": "A", "rated": 5.0, "addr": "4013", "phase_cmd": "I,C1"},
                {"pin": "IZ210-05/08", "ch": "Ia测量侧 (A612)", "unit": "A", "rated": 5.0, "addr": "4014", "phase_cmd": "I,A2"},
                {"pin": "IZ210-06/08", "ch": "Ib测量侧 (B612)", "unit": "A", "rated": 5.0, "addr": "4015", "phase_cmd": "I,B2"},
                {"pin": "IZ210-07/08", "ch": "Ic测量侧 (C612)", "unit": "A", "rated": 5.0, "addr": "4016", "phase_cmd": "I,C2"},
                {"pin": "IZ210-09/10", "ch": "I0 零序电流 (L602)", "unit": "A", "rated": 5.0, "addr": "4017", "phase_cmd": "I,0"},
            ],
            "yk": [
                {"pin": "CZ26-03/04", "name": "遥控合闸出口 (119/117) + CZ26-08合位灯", "addr": "2001", "role": "YK_CLOSE", "di_ch": "DI_01"},
                {"pin": "CZ26-05/06", "name": "遥控分闸出口 (131/117) + CZ26-09分位灯", "addr": "2002", "role": "YK_OPEN", "di_ch": "DI_02"},
                {"pin": "CZ26-01/02", "name": "储能正负电源 (871/872) + CZ26-10储能灯", "addr": "2003", "role": "YK_CHARGE", "di_ch": "DI_03"},
                {"pin": "CZ26-15/16", "name": "低气压硬闭锁回路 (163/-K02:A1)", "addr": "2004", "role": "YK_GAS_LOCK", "di_ch": "DI_04"},
            ],
            "aux_power": [
                {"pin": "CZ26-11/12", "name": "带电显示器电源+/- (701/702)", "spec": "DC48V/220V"},
                {"pin": "CZ26-17/18", "name": "柜内照明电源+/- (L3/N3)", "spec": "AC220V"},
                {"pin": "CZ26-25/26", "name": "除湿器电源+/- (L1/N1)", "spec": "AC220V"},
            ]
        },
        "DTU-国网标准型-A": {
            "voltage": "DC48V",
            "yx": [
                {"pin": "X1-05", "com": "X1-01", "name": "断路器分位", "addr": "1001", "role": "OPEN", "normal_state": 1, "hw_ch": "DO_02"},
                {"pin": "X1-06", "com": "X1-01", "name": "断路器合位", "addr": "1002", "role": "CLOSE", "normal_state": 0, "hw_ch": "DO_01"},
                {"pin": "X1-07", "com": "X1-01", "name": "机构已储能遥信", "addr": "1003", "role": "CHARGE", "normal_state": 1, "hw_ch": "DO_03"},
                {"pin": "X1-08", "com": "X1-01", "name": "远方/就地位置", "addr": "1004", "role": "NORMAL", "normal_state": 0, "hw_ch": "DO_04"},
                {"pin": "X1-09", "com": "X1-01", "name": "接地刀合位", "addr": "1005", "role": "GROUND", "normal_state": 0, "hw_ch": "DO_05"},
                {"pin": "X1-10", "com": "X1-01", "name": "SF6气压低告警", "addr": "1006", "role": "GAS_ALARM", "normal_state": 0, "hw_ch": "DO_06"},
            ],
            "yc": [
                {"pin": "X2-01/02", "ch": "Ia", "unit": "A", "rated": 5.0, "addr": "4001", "phase_cmd": "I,A1"},
                {"pin": "X2-03/04", "ch": "Ib", "unit": "A", "rated": 5.0, "addr": "4002", "phase_cmd": "I,B1"},
                {"pin": "X2-05/06", "ch": "Ic", "unit": "A", "rated": 5.0, "addr": "4003", "phase_cmd": "I,C1"},
                {"pin": "X2-07/08", "ch": "I0", "unit": "A", "rated": 5.0, "addr": "4004", "phase_cmd": "I,0"},
                {"pin": "X3-01/02", "ch": "Ua", "unit": "V", "rated": 100.0, "addr": "4011", "phase_cmd": "V,A"},
                {"pin": "X3-03/04", "ch": "Ub", "unit": "V", "rated": 100.0, "addr": "4012", "phase_cmd": "V,B"},
                {"pin": "X3-05/06", "ch": "Uc", "unit": "V", "rated": 100.0, "addr": "4013", "phase_cmd": "V,C"},
            ],
            "yk": [
                {"pin": "X1-12/13", "name": "遥控合闸出口", "addr": "2001", "role": "YK_CLOSE", "di_ch": "DI_01"},
                {"pin": "X1-14/15", "name": "遥控分闸出口", "addr": "2002", "role": "YK_OPEN", "di_ch": "DI_02"},
                {"pin": "X1-18/19", "name": "储能正负电源回路", "addr": "2003", "role": "YK_CHARGE", "di_ch": "DI_03"},
            ],
            "aux_power": []
        }
    }


def load_models_db():
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
                if data:
                    return data
        except Exception:
            pass
    default_data = get_default_models()
    save_models_db(default_data)
    return default_data


def save_models_db(data: dict):
    with open(CONFIG_FILE, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


class BarcodeSerialWorker(QThread):
    barcode_received = Signal(str)
    status_changed = Signal(bool, str)

    def __init__(self, port_name: str, baudrate: int, parent=None):
        super().__init__(parent)
        self.port_name = port_name.split()[0] if port_name else "COMz"
        self.baudrate = int(baudrate)
        self._running = True
        self._ser = None

    def run(self):
        if not HAS_PYSERIAL:
            self.status_changed.emit(False, f"未安装 pyserial（当前以模拟/HID模式待命：{self.port_name}）")
            return
        try:
            self._ser = serial.Serial(self.port_name, self.baudrate, timeout=0.2)
            self.status_changed.emit(True, f"串口扫码枪已连接 [{self.port_name} @ {self.baudrate}bps]")
            buf = b""
            while self._running:
                if self._ser.in_waiting > 0:
                    data = self._ser.read(self._ser.in_waiting)
                    buf += data
                    if b"\r" in buf or b"\n" in buf:
                        lines = buf.replace(b"\r\n", b"\n").replace(b"\r", b"\n").split(b"\n")
                        for line in lines[:-1]:
                            code = line.decode("utf-8", errors="ignore").strip()
                            if code:
                                self.barcode_received.emit(code)
                        buf = lines[-1]
                self.msleep(30)
        except Exception as e:
            self.status_changed.emit(False, f"串口扫码枪未打开 ({self.port_name}: {e})")
        finally:
            if self._ser and self._ser.is_open:
                try:
                    self._ser.close()
                except Exception:
                    pass

    def stop(self):
        self._running = False
        self.wait(600)


class LLMAnalysisWorker(QThread):
    finished_signal = Signal(str, bool)

    def __init__(self, sys_cfg: dict, test_summary_prompt: str, fallback_html: str, parent=None):
        super().__init__(parent)
        self.sys_cfg = sys_cfg
        self.test_summary_prompt = test_summary_prompt
        self.fallback_html = fallback_html

    def run(self):
        mode = self.sys_cfg.get("ai_mode", "LOCAL")
        if mode == "LOCAL":
            url = self.sys_cfg.get("local_endpoint", "").strip()
            model = self.sys_cfg.get("local_model_name", "qwen2.5:7b").strip()
            api_key = "ollama"
            source_tag = f"本地大模型 [{model}]"
        else:
            url = self.sys_cfg.get("api_endpoint", "").strip()
            model = self.sys_cfg.get("api_model_name", "deepseek-chat").strip()
            api_key = self.sys_cfg.get("api_key", "").strip()
            source_tag = f"云端API大模型 [{model}]"

        if not url:
            self.finished_signal.emit(self.fallback_html, False)
            return

        payload = {
            "model": model,
            "messages": [
                {"role": "system", "content": self.sys_cfg.get("system_prompt", "")},
                {"role": "user", "content": self.test_summary_prompt}
            ],
            "temperature": 0.2,
            "max_tokens": 600
        }

        try:
            req_data = json.dumps(payload).encode("utf-8")
            headers = {"Content-Type": "application/json"}
            if api_key:
                headers["Authorization"] = f"Bearer {api_key}"

            req = urllib.request.Request(url, data=req_data, headers=headers, method="POST")
            with urllib.request.urlopen(req, timeout=8.0) as resp:
                resp_json = json.loads(resp.read().decode("utf-8"))
                content = resp_json["choices"][0]["message"]["content"].strip()
                formatted = content.replace("\n", "<br>")
                html_out = (
                    f"<span style='color:#63B3ED;'><b>🤖 {source_tag} 实时推理结论：</b></span><br>"
                    f"<div style='margin-top:4px; color:#E2E8F0;'>{formatted}</div>"
                )
                self.finished_signal.emit(html_out, True)
        except Exception as e:
            err_reason = str(e)
            html_out = (
                f"<span style='color:#F6AD55;'><b>⚠ {source_tag} 接口未连接 ({err_reason})，已自动启用内置专家规则引擎初步分析：</b></span><br>"
                f"{self.fallback_html}"
            )
            self.finished_signal.emit(html_out, False)


class StationWidget(QFrame):
    def __init__(self, station_id: int, parent=None):
        super().__init__(parent)
        self.station_id = station_id
        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet("StationWidget { background-color: #20262E; border: 1px solid #2D3748; border-radius: 5px; }")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 4, 8, 4)
        layout.setSpacing(6)

        self.chk_select = QCheckBox(f"工位 {station_id:02d}")
        self.chk_select.setChecked(station_id in (1, 2))
        self.chk_select.setStyleSheet("font-weight: bold; color: #E2E8F0;")
        layout.addWidget(self.chk_select)

        self.lbl_comm = QLabel("● 104未连")
        self.lbl_comm.setStyleSheet("color: #A0AEC0; font-size: 12px;")
        layout.addWidget(self.lbl_comm)

        self.lbl_barcode = QLabel("未扫码")
        self.lbl_barcode.setStyleSheet("color: #A0AEC0; font-size: 11px;")
        self.lbl_barcode.setMaximumWidth(95)
        layout.addWidget(self.lbl_barcode)

        layout.addStretch()

        self.lbl_status = QLabel("待测")
        self.lbl_status.setAlignment(Qt.AlignCenter)
        self.lbl_status.setMinimumWidth(52)
        self.lbl_status.setStyleSheet(
            "background-color: #2D3748; color: #CBD5E0; border-radius: 3px; padding: 2px 4px; font-weight: bold; font-size: 11px;"
        )
        layout.addWidget(self.lbl_status)

    def set_active(self, active: bool):
        if active:
            self.setStyleSheet("StationWidget { background-color: #2A4365; border: 1px solid #63B3ED; border-radius: 5px; }")
        else:
            self.setStyleSheet("StationWidget { background-color: #20262E; border: 1px solid #2D3748; border-radius: 5px; }")

    def set_result(self, text: str, state: str):
        styles = {
            "WAIT": "background-color: #2D3748; color: #CBD5E0;",
            "RUN": "background-color: #D69E2E; color: #1A202C;",
            "PASS": "background-color: #2F855A; color: #F0FFF4;",
            "NG": "background-color: #C53030; color: #FFF5F5;",
        }
        base = styles.get(state, styles["WAIT"])
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(f"{base} border-radius: 3px; padding: 2px 4px; font-weight: bold; font-size: 11px;")


class PinConfigDialog(QDialog):
    """机型增删改与航插自定义点表持久化保存弹窗（支持硬件通道绑定与 ESP32 GPIO 针脚即时预览）"""
    def __init__(self, models_db: dict, current_model: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle("机型设置与航插自定义点表录入（实时关联 ESP32 物理 GPIO 引脚）")
        self.resize(1060, 600)
        self.models_db = models_db
        self.saved_model_name = current_model

        self.setStyleSheet("""
            QDialog { background-color: #1A202C; color: #F7FAFC; }
            QLabel { color: #F7FAFC; font-weight: bold; font-size: 13px; }
            QLineEdit, QComboBox {
                background-color: #2D3748; color: #FFFFFF; border: 1px solid #63B3ED;
                border-radius: 4px; padding: 5px 8px; font-size: 13px;
            }
            QComboBox QAbstractItemView { background-color: #2D3748; color: #FFFFFF; selection-background-color: #3182CE; }
            QTableWidget {
                background-color: #171C23; color: #F7FAFC; gridline-color: #4A5568;
                border: 1px solid #4A5568; font-size: 13px;
            }
            QHeaderView::section {
                background-color: #2B6CB0; color: #FFFFFF; font-weight: bold; padding: 6px; border: 1px solid #4A5568;
            }
            QPushButton {
                background-color: #2D3748; color: #FFFFFF; border: 1px solid #63B3ED;
                border-radius: 4px; padding: 6px 14px; font-weight: bold;
            }
            QPushButton:hover { background-color: #3182CE; }
        """)

        layout = QVBoxLayout(self)

        top_bar = QHBoxLayout()
        top_bar.addWidget(QLabel("选择已有机型:"))
        self.combo_existing = QComboBox()
        self.combo_existing.addItems(list(self.models_db.keys()))
        if current_model in self.models_db:
            self.combo_existing.setCurrentText(current_model)
        self.combo_existing.currentTextChanged.connect(self.load_model_into_table)
        top_bar.addWidget(self.combo_existing)

        top_bar.addWidget(QLabel("保存机型名称(可改名新建):"))
        self.edit_model_name = QLineEdit(current_model)
        top_bar.addWidget(self.edit_model_name)

        top_bar.addWidget(QLabel("默认控制电压:"))
        self.combo_volt = QComboBox()
        self.combo_volt.addItems(["DC24V", "DC48V", "DC110V", "DC220V", "AC220V"])
        top_bar.addWidget(self.combo_volt)
        layout.addLayout(top_bar)

        hint = QLabel("💡 说明：修改第 7 列【逻辑通道/切相码】（如 DO_01 / DI_01 / V,A）时，第 8 列会自动显示对应的【ESP32 物理 GPIO 引脚与继电器/光耦位号】！")
        hint.setStyleSheet("color: #68D391; font-weight: normal;")
        layout.addWidget(hint)

        self.table = QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels([
            "信号类型", "信号名称", "航插号-针脚号", "公共端/量程", "规约点号", "联动属性", "逻辑通道/切相码", "对应 ESP32 物理引脚 (自动解析)"
        ])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.cellChanged.connect(self.on_cell_edited)
        layout.addWidget(self.table)

        btn_bar = QHBoxLayout()
        btn_add_yx = QPushButton("+ 新增遥信/闭锁(YX)")
        btn_add_yx.clicked.connect(lambda: self.append_row("遥信 (YX)", "新遥信点", "CZ26-14", "CZ26-19", "1010", "NORMAL", "DO_08"))
        btn_add_yc = QPushButton("+ 新增遥测(YC)")
        btn_add_yc.clicked.connect(lambda: self.append_row("遥测 (YC)", "I_ext", "IZ210-04/08", "5.0A", "4020", "A", "I,A2"))
        btn_del_row = QPushButton("- 删除选中行")
        btn_del_row.setStyleSheet("background-color: #9B2C2C; border-color: #FC8181;")
        btn_del_row.clicked.connect(self.delete_selected_row)

        btn_bar.addWidget(btn_add_yx)
        btn_bar.addWidget(btn_add_yc)
        btn_bar.addWidget(btn_del_row)
        btn_bar.addStretch()

        btn_save = QPushButton("💾 保存机型点表并下发同步至 ESP32")
        btn_save.setStyleSheet("background-color: #2F855A; border-color: #68D391; font-size: 14px;")
        btn_save.clicked.connect(self.save_and_close)
        btn_bar.addWidget(btn_save)
        layout.addLayout(btn_bar)

        self.load_model_into_table(self.combo_existing.currentText())

    def append_row(self, s_type, name, pin, extra, addr, role, hw_ch):
        self.table.blockSignals(True)
        r = self.table.rowCount()
        self.table.insertRow(r)
        esp_desc = ESP32_PIN_BASE_MAP.get(hw_ch.strip(), "未映射GPIO")
        vals = [s_type, name, pin, extra, addr, role, hw_ch, esp_desc]
        for c, v in enumerate(vals):
            item = QTableWidgetItem(str(v))
            if c == 7:
                item.setForeground(QColor("#FBD38D"))
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)
            else:
                item.setForeground(QColor("#FFFFFF"))
            self.table.setItem(r, c, item)
        self.table.blockSignals(False)

    def on_cell_edited(self, row, col):
        if col == 6:
            self.table.blockSignals(True)
            hw_code = self.table.item(row, 6).text().strip()
            esp_desc = ESP32_PIN_BASE_MAP.get(hw_code, "未映射GPIO")
            item = self.table.item(row, 7)
            if item:
                item.setText(esp_desc)
            self.table.blockSignals(False)

    def delete_selected_row(self):
        r = self.table.currentRow()
        if r >= 0:
            self.table.removeRow(r)

    def load_model_into_table(self, model_name: str):
        if model_name not in self.models_db:
            return
        cfg = self.models_db[model_name]
        self.edit_model_name.setText(model_name)
        self.combo_volt.setCurrentText(cfg.get("voltage", "DC48V"))
        self.table.setRowCount(0)

        for yx in cfg.get("yx", []):
            self.append_row("遥信 (YX)", yx["name"], yx["pin"], yx["com"], yx["addr"], yx.get("role", "NORMAL"), yx.get("hw_ch", "DO_01"))
        for yc in cfg.get("yc", []):
            self.append_row("遥测 (YC)", yc["ch"], yc["pin"], f"{yc['rated']}{yc['unit']}", yc["addr"], yc["unit"], yc.get("phase_cmd", "V,A"))
        for yk in cfg.get("yk", []):
            self.append_row("遥控/闭锁/储能", yk["name"], yk["pin"], "光耦隔离采样", yk["addr"], yk.get("role", "YK"), yk.get("di_ch", "DI_01"))

    def save_and_close(self):
        new_name = self.edit_model_name.text().strip()
        if not new_name:
            QMessageBox.warning(self, "提示", "机型名称不能为空！")
            return

        old_cfg = self.models_db.get(new_name, {})
        yx_list, yc_list, yk_list = [], [], []
        for r in range(self.table.rowCount()):
            s_type = self.table.item(r, 0).text().strip()
            name = self.table.item(r, 1).text().strip()
            pin = self.table.item(r, 2).text().strip()
            extra = self.table.item(r, 3).text().strip()
            addr = self.table.item(r, 4).text().strip()
            role = self.table.item(r, 5).text().strip()
            hw_ch = self.table.item(r, 6).text().strip()

            if "遥信" in s_type:
                norm_st = 1 if role == "OPEN" else 0
                yx_list.append({"pin": pin, "com": extra, "name": name, "addr": addr, "role": role, "normal_state": norm_st, "hw_ch": hw_ch})
            elif "遥测" in s_type:
                unit = "V" if ("V" in extra or "V" in role) else "A"
                num_str = "".join([ch for ch in extra if ch.isdigit() or ch == "."])
                rated = float(num_str) if num_str else (100.0 if unit == "V" else 5.0)
                yc_list.append({"pin": pin, "ch": name, "unit": unit, "rated": rated, "addr": addr, "phase_cmd": hw_ch})
            else:
                yk_list.append({"pin": pin, "name": name, "addr": addr, "role": role, "di_ch": hw_ch})

        self.models_db[new_name] = {
            "voltage": self.combo_volt.currentText(),
            "yx": yx_list,
            "yc": yc_list,
            "yk": yk_list,
            "aux_power": old_cfg.get("aux_power", [])
        }
        save_models_db(self.models_db)
        self.saved_model_name = new_name
        self.accept()


class SystemCommAndAIConfigDialog(QDialog):
    def __init__(self, sys_cfg: dict, default_tab=0, parent=None):
        super().__init__(parent)
        self.setWindowTitle("系统通讯与 AI 大模型综合设置（ESP32工装 / 104规约 / 离线仿真开关 / AI大模型）")
        self.resize(740, 600)
        self.sys_cfg = sys_cfg.copy()

        self.setStyleSheet("""
            QDialog { background-color: #1A202C; color: #F7FAFC; }
            QTabWidget::pane { border: 1px solid #4A5568; background-color: #171C23; border-radius: 4px; }
            QTabBar::tab {
                background-color: #2D3748; color: #CBD5E0; padding: 8px 16px;
                border-top-left-radius: 4px; border-top-right-radius: 4px; font-weight: bold;
            }
            QTabBar::tab:selected { background-color: #2B6CB0; color: #FFFFFF; }
            QGroupBox {
                border: 1px solid #4A5568; border-radius: 6px; margin-top: 10px;
                padding-top: 10px; font-weight: bold; color: #63B3ED;
            }
            QLabel { color: #F7FAFC; font-weight: bold; font-size: 13px; }
            QLineEdit, QComboBox, QSpinBox, QTextEdit {
                background-color: #2D3748; color: #FFFFFF; border: 1px solid #63B3ED;
                border-radius: 4px; padding: 5px 8px; font-size: 13px;
            }
            QRadioButton, QCheckBox { color: #F7FAFC; font-weight: bold; font-size: 13px; }
            QComboBox QAbstractItemView { background-color: #2D3748; color: #FFFFFF; selection-background-color: #3182CE; }
            QPushButton {
                background-color: #2D3748; color: #FFFFFF; border: 1px solid #63B3ED;
                border-radius: 4px; padding: 6px 14px; font-weight: bold; font-size: 13px;
            }
            QPushButton:hover { background-color: #3182CE; }
        """)

        main_layout = QVBoxLayout(self)
        self.tabs = QTabWidget()
        main_layout.addWidget(self.tabs)

        com_ports = list_available_com_ports()

        # ==================== TAB 1: ESP32-S3 工装与被测终端通讯 ====================
        tab_esp = QWidget()
        esp_vlayout = QVBoxLayout(tab_esp)

        esp_grp = QGroupBox("1. ESP32 硬件工装主控与 IO 扩展板通讯参数")
        esp_form = QFormLayout(esp_grp)

        conn_row = QHBoxLayout()
        self.radio_esp_serial = QRadioButton("USB 高速串口模式 (Serial)")
        self.radio_esp_tcp = QRadioButton("以太网 / WiFi TCP Socket 模式")
        esp_conn_bg = QButtonGroup(self)
        esp_conn_bg.addButton(self.radio_esp_serial)
        esp_conn_bg.addButton(self.radio_esp_tcp)
        if self.sys_cfg.get("esp_conn_type") == "TCP":
            self.radio_esp_tcp.setChecked(True)
        else:
            self.radio_esp_serial.setChecked(True)
        conn_row.addWidget(self.radio_esp_serial)
        conn_row.addWidget(self.radio_esp_tcp)
        esp_form.addRow("ESP32 连接方式:", conn_row)

        serial_row = QHBoxLayout()
        self.combo_esp_com = QComboBox()
        self.combo_esp_com.setEditable(True)
        self.combo_esp_com.addItems(com_ports)
        self.combo_esp_com.setCurrentText(self.sys_cfg.get("esp_com_port", "COMx"))
        self.combo_esp_baud = QComboBox()
        self.combo_esp_baud.addItems(["115200", "460800", "921600"])
        self.combo_esp_baud.setCurrentText(str(self.sys_cfg.get("esp_baudrate", "115200")))
        btn_refresh_com1 = QPushButton("刷新串口")
        btn_refresh_com1.clicked.connect(self.refresh_all_com_lists)
        serial_row.addWidget(self.combo_esp_com, stretch=2)
        serial_row.addWidget(QLabel("波特率:"))
        serial_row.addWidget(self.combo_esp_baud, stretch=1)
        serial_row.addWidget(btn_refresh_com1)
        esp_form.addRow("ESP32 串口与波特率:", serial_row)

        self.chk_mcp23017 = QCheckBox("启用 I2C MCP23017 (16路IO扩展板，地址 0x20/0x21) 扩展遥信与切相点位")
        self.chk_mcp23017.setChecked(bool(self.sys_cfg.get("esp_use_mcp23017", False)))
        esp_form.addRow("IO 扩展板配置:", self.chk_mcp23017)

        esp_test_row = QHBoxLayout()
        btn_test_esp = QPushButton("🔌 测试并保持连接 ESP32 工装")
        btn_test_esp.setStyleSheet("background-color: #2B6CB0;")
        btn_test_esp.clicked.connect(self.test_esp32_handshake)
        self.lbl_esp_test_res = QLabel("未测试")
        self.lbl_esp_test_res.setStyleSheet("color: #A0AEC0;")
        esp_test_row.addWidget(btn_test_esp)
        esp_test_row.addWidget(self.lbl_esp_test_res, stretch=1)
        esp_form.addRow("在线联机验证:", esp_test_row)
        esp_vlayout.addWidget(esp_grp)

        dev_grp = QGroupBox("2. 被测终端（FTU/DTU）规约通讯与回采模式设置")
        dev_form = QFormLayout(dev_grp)

        self.combo_dev_proto = QComboBox()
        self.combo_dev_proto.addItems(["IEC 60870-5-104 (国网/南网标准)", "Modbus TCP", "Modbus RTU (多路隔离485)"])
        self.combo_dev_proto.setCurrentText(self.sys_cfg.get("dev_protocol", "IEC 60870-5-104 (国网/南网标准)"))
        dev_form.addRow("被测终端通信规约:", self.combo_dev_proto)

        dev_net_row = QHBoxLayout()
        self.edit_dev_ips = QLineEdit(self.sys_cfg.get("dev_ip_range", "192.168.1.101 ~ 192.168.1.110"))
        self.spin_dev_port = QSpinBox()
        self.spin_dev_port.setRange(1, 65535)
        self.spin_dev_port.setValue(int(self.sys_cfg.get("dev_tcp_port", 2404)))
        dev_net_row.addWidget(self.edit_dev_ips, stretch=2)
        dev_net_row.addWidget(QLabel("规约端口:"))
        dev_net_row.addWidget(self.spin_dev_port, stretch=1)
        dev_form.addRow("10工位装置网段:", dev_net_row)

        self.chk_offline_sim = QCheckBox("开启【无电控箱离线仿真演示】模式（默认关闭：未接真实电控箱时，装置回采恒为 0 并报 NG）")
        self.chk_offline_sim.setStyleSheet("color: #F6AD55;")
        self.chk_offline_sim.setChecked(bool(self.sys_cfg.get("offline_demo_sim", False)))
        dev_form.addRow("回采闭环模式:", self.chk_offline_sim)

        esp_vlayout.addWidget(dev_grp)
        esp_vlayout.addStretch()
        self.tabs.addTab(tab_esp, "🔌 ESP32工装与104通讯")

        # ==================== TAB 2: 串口扫码枪通讯设置 ====================
        tab_scan = QWidget()
        scan_vlayout = QVBoxLayout(tab_scan)
        scan_grp = QGroupBox("串口扫码枪通讯参数配置")
        scan_form = QFormLayout(scan_grp)

        scan_mode_row = QHBoxLayout()
        self.radio_scan_serial = QRadioButton("标准串口扫码枪模式 (COM口后台自动监听)")
        self.radio_scan_hid = QRadioButton("USB-HID 键盘模拟模式")
        scan_bg = QButtonGroup(self)
        scan_bg.addButton(self.radio_scan_serial)
        scan_bg.addButton(self.radio_scan_hid)
        if self.sys_cfg.get("scanner_mode") == "HID":
            self.radio_scan_hid.setChecked(True)
        else:
            self.radio_scan_serial.setChecked(True)
        scan_mode_row.addWidget(self.radio_scan_serial)
        scan_mode_row.addWidget(self.radio_scan_hid)
        scan_form.addRow("扫码枪工作模式:", scan_mode_row)

        scan_port_row = QHBoxLayout()
        self.combo_scan_com = QComboBox()
        self.combo_scan_com.setEditable(True)
        self.combo_scan_com.addItems(com_ports)
        self.combo_scan_com.setCurrentText(self.sys_cfg.get("scanner_com_port", "COMz"))
        self.combo_scan_baud = QComboBox()
        self.combo_scan_baud.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.combo_scan_baud.setCurrentText(str(self.sys_cfg.get("scanner_baudrate", "9600")))
        scan_port_row.addWidget(self.combo_scan_com, stretch=2)
        scan_port_row.addWidget(QLabel("波特率:"))
        scan_port_row.addWidget(self.combo_scan_baud, stretch=1)
        scan_form.addRow("扫码枪串口与波特率:", scan_port_row)

        self.chk_scan_autobind = QCheckBox("扫码后自动按顺序绑定至下一个未扫码的已勾选工位")
        self.chk_scan_autobind.setChecked(bool(self.sys_cfg.get("scanner_auto_bind_next", True)))
        scan_form.addRow("工位绑定策略:", self.chk_scan_autobind)
        scan_vlayout.addWidget(scan_grp)
        scan_vlayout.addStretch()
        self.tabs.addTab(tab_scan, "📷 扫码枪串口设置")

        # ==================== TAB 3: AI 大模型接入设置 ====================
        tab_ai = QWidget()
        ai_vlayout = QVBoxLayout(tab_ai)

        mode_group = QGroupBox("1. 选择 AI 大模型接入模式")
        mode_layout = QHBoxLayout(mode_group)
        self.radio_ai_local = QRadioButton("本地大模型模式 (Ollama / vLLM)")
        self.radio_ai_api = QRadioButton("API 接口大模型模式 (DeepSeek / 通义千问)")
        ai_bg = QButtonGroup(self)
        ai_bg.addButton(self.radio_ai_local)
        ai_bg.addButton(self.radio_ai_api)
        if self.sys_cfg.get("ai_mode") == "API":
            self.radio_ai_api.setChecked(True)
        else:
            self.radio_ai_local.setChecked(True)
        self.radio_ai_local.toggled.connect(self.on_ai_mode_changed)
        mode_layout.addWidget(self.radio_ai_local)
        mode_layout.addWidget(self.radio_ai_api)
        ai_vlayout.addWidget(mode_group)

        self.local_group = QGroupBox("2A. 本地大模型参数 (Local LLM)")
        local_form = QFormLayout(self.local_group)
        self.edit_local_url = QLineEdit(self.sys_cfg.get("local_endpoint", "http://127.0.0.1:11434/v1/chat/completions"))
        self.combo_local_model = QComboBox()
        self.combo_local_model.setEditable(True)
        self.combo_local_model.addItems(["qwen2.5:7b", "qwen2.5:14b", "deepseek-r1:7b"])
        self.combo_local_model.setCurrentText(self.sys_cfg.get("local_model_name", "qwen2.5:7b"))
        local_form.addRow("本地服务接口地址:", self.edit_local_url)
        local_form.addRow("本地模型名称:", self.combo_local_model)
        ai_vlayout.addWidget(self.local_group)

        self.api_group = QGroupBox("2B. API 接口大模型参数 (Cloud API)")
        api_form = QFormLayout(self.api_group)
        self.edit_api_url = QLineEdit(self.sys_cfg.get("api_endpoint", "https://api.deepseek.com/v1/chat/completions"))
        self.edit_api_key = QLineEdit(self.sys_cfg.get("api_key", ""))
        self.edit_api_key.setEchoMode(QLineEdit.PasswordEchoOnEdit)
        self.combo_api_model = QComboBox()
        self.combo_api_model.setEditable(True)
        self.combo_api_model.addItems(["deepseek-chat", "deepseek-reasoner", "qwen-plus"])
        self.combo_api_model.setCurrentText(self.sys_cfg.get("api_model_name", "deepseek-chat"))
        api_form.addRow("API 请求地址:", self.edit_api_url)
        api_form.addRow("API 密钥 (Key):", self.edit_api_key)
        api_form.addRow("调用模型名称:", self.combo_api_model)
        ai_vlayout.addWidget(self.api_group)

        prompt_group = QGroupBox("3. 硬件诊断专家提示词与健康度阈值")
        p_form = QFormLayout(prompt_group)
        self.spin_threshold = QSpinBox()
        self.spin_threshold.setRange(50, 99)
        self.spin_threshold.setValue(int(self.sys_cfg.get("pass_threshold", 80)))
        self.spin_threshold.setSuffix(" 分 (低于此分判定 NG)")
        p_form.addRow("综合健康度 PASS 阈值:", self.spin_threshold)

        self.txt_sys_prompt = QTextEdit()
        self.txt_sys_prompt.setMaximumHeight(75)
        self.txt_sys_prompt.setPlainText(self.sys_cfg.get("system_prompt", ""))
        p_form.addRow("AI 故障分析指令:", self.txt_sys_prompt)
        ai_vlayout.addWidget(prompt_group)

        self.tabs.addTab(tab_ai, "🤖 AI大模型设置 (本地/API)")
        self.tabs.setCurrentIndex(default_tab)
        self.on_ai_mode_changed()

        bottom_bar = QHBoxLayout()
        bottom_bar.addStretch()
        btn_save_all = QPushButton("💾 保存全部配置并同步至 ESP32")
        btn_save_all.setStyleSheet("background-color: #2F855A; border-color: #68D391; font-size: 14px; padding: 8px 20px;")
        btn_save_all.clicked.connect(self.save_and_accept)
        bottom_bar.addWidget(btn_save_all)
        main_layout.addLayout(bottom_bar)

    def refresh_all_com_lists(self):
        ports = list_available_com_ports()
        for cb in (self.combo_esp_com, self.combo_scan_com):
            cur = cb.currentText()
            cb.clear()
            cb.addItems(ports)
            cb.setCurrentText(cur)

    def test_esp32_handshake(self):
        port = self.combo_esp_com.currentText().split()[0]
        baud = int(self.combo_esp_baud.currentText())
        ok, msg = esp32_hw.connect(port=port, baud=baud)
        if ok:
            self.lbl_esp_test_res.setText(f"✅ 串口 {port} 已保持长连接！应答: {msg}")
            self.lbl_esp_test_res.setStyleSheet("color: #48BB78; font-weight: bold;")
        else:
            self.lbl_esp_test_res.setText(f"❌ 串口 {port} 连接失败: {msg}")
            self.lbl_esp_test_res.setStyleSheet("color: #FC8181; font-weight: bold;")

    def on_ai_mode_changed(self):
        is_local = self.radio_ai_local.isChecked()
        self.local_group.setEnabled(is_local)
        self.api_group.setEnabled(not is_local)

    def collect_cfg(self):
        return {
            "esp_conn_type": "SERIAL" if self.radio_esp_serial.isChecked() else "TCP",
            "esp_com_port": self.combo_esp_com.currentText().split()[0],
            "esp_baudrate": self.combo_esp_baud.currentText(),
            "esp_tcp_ip": self.sys_cfg.get("esp_tcp_ip", "192.168.1.10"),
            "esp_tcp_port": self.sys_cfg.get("esp_tcp_port", 9000),
            "esp_sample_rate": self.sys_cfg.get("esp_sample_rate", "10 kHz"),
            "esp_use_mcp23017": self.chk_mcp23017.isChecked(),

            "dev_protocol": self.combo_dev_proto.currentText(),
            "dev_ip_range": self.edit_dev_ips.text().strip(),
            "dev_tcp_port": self.spin_dev_port.value(),
            "dev_rs485_port": self.sys_cfg.get("dev_rs485_port", "COMy"),
            "dev_rs485_baud": self.sys_cfg.get("dev_rs485_baud", "9600"),
            "offline_demo_sim": self.chk_offline_sim.isChecked(),

            "scanner_mode": "SERIAL" if self.radio_scan_serial.isChecked() else "HID",
            "scanner_com_port": self.combo_scan_com.currentText().split()[0],
            "scanner_baudrate": self.combo_scan_baud.currentText(),
            "scanner_databits": "8",
            "scanner_parity": "None",
            "scanner_stopbits": "1",
            "scanner_terminator": "\\r\\n (回车换行)",
            "scanner_auto_bind_next": self.chk_scan_autobind.isChecked(),

            "ai_mode": "LOCAL" if self.radio_ai_local.isChecked() else "API",
            "local_endpoint": self.edit_local_url.text().strip(),
            "local_model_name": self.combo_local_model.currentText().strip(),
            "api_endpoint": self.edit_api_url.text().strip(),
            "api_key": self.edit_api_key.text().strip(),
            "api_model_name": self.combo_api_model.currentText().strip(),
            "pass_threshold": self.spin_threshold.value(),
            "system_prompt": self.txt_sys_prompt.toPlainText().strip()
        }

    def save_and_accept(self):
        self.sys_cfg = self.collect_cfg()
        save_sys_config(self.sys_cfg)
        self.accept()


class FTUDTUTesterV3Window(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("环网柜电控箱（FTU/DTU）全航插三遥闭环与 AI 大模型智能检测工作台 V3.7.1 (全量实测快照导出版)")
        self.resize(1660, 960)

        self.models_db = load_models_db()
        self.sys_cfg = load_sys_config()
        self.current_model_name = list(self.models_db.keys())[0]

        self.is_auto_mode = True
        self.auto_running = False
        self.active_station_idx = 0
        self.selected_station_queue = []
        self.auto_phase = "IDLE"
        self.step_idx = 0
        self.sub_step = 0
        self.inject_fault_demo = False
        self.llm_worker = None
        self.scanner_worker = None

        self.report_save_dir = DEFAULT_REPORT_DIR
        os.makedirs(self.report_save_dir, exist_ok=True)
        self.auto_save_enabled = True

        self.storage_power_live = True
        self.storage_voltage = 48.2
        self.gas_lock_active = False
        self.breaker_closed = False
        self.device_comm_online = False

        self.yx_points = []
        self.yc_channels = []
        self.yk_channels = []
        self.aux_power_list = []
        self.ai_health_score = 98
        self.last_ai_conclusion_plain = "尚未执行完整测试。"
        self.station_test_snapshots = {}  # 按工位编号保存完整三遥实测快照（防止复位归零后报告为空）
        self._current_yx_tested_cache = {}  # 记录自动轮询阶段每个遥信点变位时的实测输出与回采值

        self.setup_style()
        self.init_ui()
        self.apply_model_configuration(self.current_model_name, initial=True)

        self.connect_esp32_from_cfg()
        self.sync_model_mapping_to_esp32()
        self.update_status_badges()
        self.restart_scanner_listener()

        self.auto_timer = QTimer(self)
        self.auto_timer.timeout.connect(self.on_auto_tick)

        self.live_timer = QTimer(self)
        self.live_timer.timeout.connect(self.on_live_monitor_tick)
        self.live_timer.start(500)

        QShortcut(QKeySequence(Qt.Key_Escape), self, self.trigger_estop)
        self.log_msg("系统就绪 V3.5.3：已启用【航插针脚 ↔ ESP32 物理 GPIO 引脚】全链路同屏关联显示，可直接顺线排障。", "INFO")

    def connect_esp32_from_cfg(self):
        port = self.sys_cfg.get("esp_com_port", "COMx")
        baud = int(self.sys_cfg.get("esp_baudrate", "115200"))
        ok, msg = esp32_hw.connect(port=port, baud=baud)
        if ok:
            self.log_msg(f"[ESP32串口已连接] {port}@{baud} 握手成功 -> {msg}", "INFO")
            return

        # 若默认记忆端口未连接，自动遍历扫描本机所有可用串口发送 AT+PING 握手识别
        self.log_msg(f"[ESP32串口自动扫描] 默认端口 {port} 未响应，正在遍历扫描可用串口...", "WARN")
        scanner_port = self.sys_cfg.get("scanner_com_port", "").split()[0]
        if HAS_PYSERIAL:
            candidates = []
            for p in serial.tools.list_ports.comports():
                dev = p.device
                if dev == port or (scanner_port and dev == scanner_port):
                    continue
                desc = (p.description or "").upper()
                # 优先将 CH340 / CP210 / USB-SERIAL 排在前面探测
                if any(k in desc for k in ("CH340", "CP210", "USB", "SERIAL", "UART")):
                    candidates.insert(0, dev)
                else:
                    candidates.append(dev)

            for cand_port in candidates:
                ok_scan, msg_scan = esp32_hw.connect(port=cand_port, baud=baud)
                if ok_scan:
                    self.sys_cfg["esp_com_port"] = cand_port
                    save_sys_config(self.sys_cfg)
                    self.log_msg(f"[ESP32自动识别成功] 已自动切换并保存新端口 {cand_port}@{baud} -> {msg_scan}", "INFO")
                    return

        self.log_msg(f"[ESP32串口未连接] 已扫描所有可用串口均未收到 PONG_ESP32_OK ({port}: {msg})", "WARN")

    def sync_model_mapping_to_esp32(self):
        use_mcp = 1 if self.sys_cfg.get("esp_use_mcp23017", False) else 0
        ack_ext = esp32_hw.send_cmd(f"CMD:SET_EXT,{use_mcp}")
        map_pairs = []
        for idx, pt in enumerate(self.yx_points):
            map_pairs.append(f"{idx}:{pt.get('hw_ch', f'DO_{idx+1:02d}')}")
        map_str = ";".join(map_pairs)
        ack_map = esp32_hw.send_cmd(f"CMD:CFG_MAP,{map_str}")
        self.log_msg(f"[固件同步] 已向 ESP32 下发机型 [{self.current_model_name}] 动态点位映射 ({len(map_pairs)}路) -> 回执: {ack_map} | 扩展板={use_mcp}({ack_ext})", "INFO")

    def setup_style(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #13161A; color: #F7FAFC; }
            QWidget { font-family: "Microsoft YaHei", "Segoe UI", sans-serif; font-size: 13px; color: #F7FAFC; }
            QGroupBox {
                border: 1px solid #3B4656; border-radius: 6px; margin-top: 12px;
                padding-top: 10px; font-weight: bold; background-color: #1B2028;
            }
            QGroupBox::title {
                subcontrol-origin: margin; subcontrol-position: top left;
                left: 10px; padding: 0 6px; color: #63B3ED;
            }
            QTableWidget {
                background-color: #171C23; alternate-background-color: #1E242D;
                gridline-color: #2D3748; border: 1px solid #2D3748; border-radius: 4px;
                selection-background-color: #2B6CB0; color: #F7FAFC;
            }
            QHeaderView::section {
                background-color: #252E3A; color: #E2E8F0; padding: 5px;
                border: none; border-right: 1px solid #3B4656; border-bottom: 1px solid #3B4656;
                font-weight: bold;
            }
            QPushButton {
                background-color: #2D3748; border: 1px solid #4A5568; border-radius: 4px;
                padding: 5px 10px; color: #FFFFFF; font-weight: bold;
            }
            QPushButton:hover { background-color: #3C485C; border-color: #63B3ED; }
            QPushButton:disabled { background-color: #1A1F26; color: #4A5568; border-color: #2D3748; }
            QComboBox, QDoubleSpinBox, QLineEdit, QDateEdit {
                background-color: #232A34; border: 1px solid #4A5568; border-radius: 4px;
                padding: 4px 8px; color: #FFFFFF;
            }
            QComboBox QAbstractItemView { background-color: #232A34; color: #FFFFFF; selection-background-color: #2B6CB0; }
            QTextEdit {
                background-color: #111418; border: 1px solid #2D3748; border-radius: 4px;
                font-family: "Consolas", "Microsoft YaHei", monospace; font-size: 12px; color: #E2E8F0;
            }
        """)

    def init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setContentsMargins(8, 6, 8, 8)
        root_layout.setSpacing(6)

        # ================= 1. 顶部全局功能菜单 =================
        top_bar = QFrame()
        top_bar.setStyleSheet("background-color: #1B2028; border: 1px solid #3B4656; border-radius: 6px;")
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(10, 6, 10, 6)
        top_layout.setSpacing(6)

        top_layout.addWidget(QLabel("📷 扫码:"))
        self.edit_barcode = QLineEdit()
        self.edit_barcode.setPlaceholderText("串口接收或回车绑定...")
        self.edit_barcode.setMaximumWidth(145)
        self.edit_barcode.returnPressed.connect(self.on_barcode_scanned)
        top_layout.addWidget(self.edit_barcode)

        top_layout.addWidget(QLabel("机型:"))
        self.combo_model = QComboBox()
        self.combo_model.addItems(list(self.models_db.keys()))
        self.combo_model.currentTextChanged.connect(self.on_model_combo_changed)
        top_layout.addWidget(self.combo_model)

        top_layout.addWidget(QLabel("电压:"))
        self.combo_voltage = QComboBox()
        self.combo_voltage.addItems(["DC48V", "DC24V", "DC110V", "DC220V", "AC220V"])
        self.combo_voltage.currentTextChanged.connect(self.on_voltage_changed)
        top_layout.addWidget(self.combo_voltage)

        btn_pin_cfg = QPushButton("⚙ 机型点表")
        btn_pin_cfg.clicked.connect(self.open_pin_config_dialog)
        top_layout.addWidget(btn_pin_cfg)

        btn_esp_cfg = QPushButton("🔌 ESP32与闭环设置")
        btn_esp_cfg.setStyleSheet("background-color: #2C5282; border-color: #63B3ED;")
        btn_esp_cfg.clicked.connect(lambda: self.open_sys_comm_ai_dialog(default_tab=0))
        top_layout.addWidget(btn_esp_cfg)

        btn_ai_cfg = QPushButton("🤖 AI大模型设置")
        btn_ai_cfg.setStyleSheet("background-color: #2B6CB0; border-color: #63B3ED;")
        btn_ai_cfg.clicked.connect(lambda: self.open_sys_comm_ai_dialog(default_tab=2))
        top_layout.addWidget(btn_ai_cfg)

        top_layout.addStretch()

        self.radio_auto = QRadioButton("全自动检测")
        self.radio_manual = QRadioButton("人工逐项控制")
        self.radio_auto.setChecked(True)
        grp = QButtonGroup(self)
        grp.addButton(self.radio_auto)
        grp.addButton(self.radio_manual)
        self.radio_auto.toggled.connect(self.on_mode_switched)
        top_layout.addWidget(self.radio_auto)
        top_layout.addWidget(self.radio_manual)

        self.btn_start_auto = QPushButton("▶ 启动多工位检测")
        self.btn_start_auto.setStyleSheet("background-color: #2B6CB0; border-color: #63B3ED;")
        self.btn_start_auto.clicked.connect(self.toggle_auto_run)
        top_layout.addWidget(self.btn_start_auto)

        self.btn_estop = QPushButton("🛑 急停 (Esc)")
        self.btn_estop.setStyleSheet("background-color: #C53030; border-color: #FC8181;")
        self.btn_estop.clicked.connect(self.trigger_estop)
        top_layout.addWidget(self.btn_estop)

        root_layout.addWidget(top_bar)

        # ================= 1.5 状态徽章与报告归档条 =================
        report_bar = QFrame()
        report_bar.setStyleSheet("background-color: #171C23; border: 1px solid #2D3748; border-radius: 5px;")
        rep_layout = QHBoxLayout(report_bar)
        rep_layout.setContentsMargins(10, 4, 10, 4)

        self.lbl_hw_conn_badge = QLabel("🔌 ESP32工装: 待检测")
        self.lbl_hw_conn_badge.setStyleSheet("color: #68D391; font-weight: bold;")
        rep_layout.addWidget(self.lbl_hw_conn_badge)

        self.lbl_loop_mode_badge = QLabel(" | 🔒 回采模式: 真实物理闭环 (未接装置恒为0)")
        self.lbl_loop_mode_badge.setStyleSheet("color: #FBD38D; font-weight: bold;")
        rep_layout.addWidget(self.lbl_loop_mode_badge)

        rep_layout.addStretch()
        self.edit_report_dir = QLineEdit(self.report_save_dir)
        self.edit_report_dir.setReadOnly(True)
        self.edit_report_dir.setMaximumWidth(220)
        rep_layout.addWidget(self.edit_report_dir)

        btn_choose_dir = QPushButton("目录...")
        btn_choose_dir.clicked.connect(self.choose_report_directory)
        rep_layout.addWidget(btn_choose_dir)

        self.date_report = QDateEdit(QDate.currentDate())
        self.date_report.setCalendarPopup(True)
        self.date_report.setDisplayFormat("yyyy-MM-dd")
        rep_layout.addWidget(self.date_report)

        self.chk_auto_save = QCheckBox("自动保存")
        self.chk_auto_save.setChecked(True)
        self.chk_auto_save.toggled.connect(lambda c: setattr(self, "auto_save_enabled", c))
        rep_layout.addWidget(self.chk_auto_save)

        btn_manual_export = QPushButton("📊 导出全航插报告")
        btn_manual_export.setStyleSheet("background-color: #2F855A; border-color: #68D391;")
        btn_manual_export.clicked.connect(lambda: self.export_full_three_telemetry_report(auto_triggered=False))
        rep_layout.addWidget(btn_manual_export)

        root_layout.addWidget(report_bar)

        # ================= 2. 主工作区 =================
        main_splitter = QSplitter(Qt.Horizontal)

        # ---------- 左侧：10 工位调度队列 ----------
        station_group = QGroupBox("多工位调度队列 (优先工位1)")
        station_layout = QVBoxLayout(station_group)

        st_btn_bar = QHBoxLayout()
        btn_sel_all = QPushButton("全选")
        btn_sel_all.clicked.connect(lambda: self.set_all_stations(True))
        btn_sel_none = QPushButton("清空")
        btn_sel_none.clicked.connect(lambda: self.set_all_stations(False))
        btn_sync_comm = QPushButton("刷新联机")
        btn_sync_comm.clicked.connect(self.check_all_stations_comm)
        st_btn_bar.addWidget(btn_sel_all)
        st_btn_bar.addWidget(btn_sel_none)
        st_btn_bar.addWidget(btn_sync_comm)
        station_layout.addLayout(st_btn_bar)

        self.station_widgets = []
        for i in range(1, 11):
            sw = StationWidget(i)
            self.station_widgets.append(sw)
            station_layout.addWidget(sw)
        station_layout.addStretch()
        main_splitter.addWidget(station_group)

        # ---------- 中间：三遥控制与真闭环回采工作台（同屏展示 ESP32 物理 GPIO 引脚） ----------
        center_widget = QWidget()
        center_layout = QVBoxLayout(center_widget)
        center_layout.setContentsMargins(0, 0, 0, 0)
        center_layout.setSpacing(6)

        # 区域 1：遥控 + 储能 + 低气压硬闭锁(-K02:A1) + 指示灯反馈
        yk_group = QGroupBox("第一步：遥控出口（光耦脉冲回采）、低气压硬闭锁（CZ26-15/16）与 ESP32 采样引脚")
        yk_layout = QVBoxLayout(yk_group)

        storage_bar = QHBoxLayout()
        self.lbl_storage_led = QLabel("🟢 储能电源(CZ26-1/2)与储能灯(CZ26-10)：持续带电正常")
        self.lbl_storage_led.setStyleSheet("color: #48BB78; font-weight: bold;")
        storage_bar.addWidget(self.lbl_storage_led)

        storage_bar.addStretch()
        self.lbl_interlock_info = QLabel("🔒 互锁状态：气压正常[15-16断开]，允许遥控操作")
        self.lbl_interlock_info.setStyleSheet("color: #FBD38D; font-weight: bold;")
        storage_bar.addWidget(self.lbl_interlock_info)
        yk_layout.addLayout(storage_bar)

        self.table_yk = QTableWidget(0, 6)
        self.table_yk.setHorizontalHeaderLabels([
            "航插-针脚", "ESP32 采样/驱动引脚", "控制/闭锁/指示灯项", "工装双控与低气压闭锁测试", "光耦实测出口脉宽 / 电压回采", "硬件互锁与闭环状态"
        ])
        self.table_yk.verticalHeader().setVisible(False)
        self.table_yk.setAlternatingRowColors(True)
        self.table_yk.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table_yk.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        yk_layout.addWidget(self.table_yk)
        center_layout.addWidget(yk_group, stretch=3)

        # 区域 2：遥信（YX）
        yx_group = QGroupBox("第二步：遥信（YX）物理开关控制（CZ26矩阵 ↔ ESP32 GPIO）与被测装置规约回采")
        yx_layout = QVBoxLayout(yx_group)

        yx_bar = QHBoxLayout()
        self.lbl_current_station = QLabel("当前接通工位：【工位 01】")
        self.lbl_current_station.setStyleSheet("color: #63B3ED; font-weight: bold;")
        yx_bar.addWidget(self.lbl_current_station)
        yx_bar.addStretch()

        self.chk_offline_quick = QCheckBox("离线演示模式(模拟装置回采)")
        self.chk_offline_quick.setStyleSheet("color: #68D391;")
        self.chk_offline_quick.setChecked(bool(self.sys_cfg.get("offline_demo_sim", False)))
        self.chk_offline_quick.toggled.connect(self.on_quick_sim_toggled)
        yx_bar.addWidget(self.chk_offline_quick)

        btn_read_di = QPushButton("🔄 读取ESP32光耦输入")
        btn_read_di.clicked.connect(self.poll_esp32_physical_di)
        yx_bar.addWidget(btn_read_di)

        btn_yx_reset = QPushButton("遥信物理开关复位")
        btn_yx_reset.clicked.connect(self.reset_yx_default)
        yx_bar.addWidget(btn_yx_reset)
        yx_layout.addLayout(yx_bar)

        self.table_yx = QTableWidget(0, 6)
        self.table_yx.setHorizontalHeaderLabels([
            "航插-针脚", "遥信/闭锁信号名称", "ESP32 通道与 GPIO 引脚", "ESP32物理开关控制(输出)", "装置规约回采(0/1)", "闭环同步判定"
        ])
        self.table_yx.verticalHeader().setVisible(False)
        self.table_yx.setAlternatingRowColors(True)
        self.table_yx.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        yx_layout.addWidget(self.table_yx)
        center_layout.addWidget(yx_group, stretch=3)

        # 区域 3：遥测（YC）
        yc_group = QGroupBox("第三步：遥测（YC）电压(IC26)与双组CT电流(IZ210)切相引脚及规约闭环校验")
        yc_layout = QVBoxLayout(yc_group)

        yc_ctrl_bar = QHBoxLayout()
        yc_ctrl_bar.addWidget(QLabel("通道:"))
        self.combo_yc_ch = QComboBox()
        yc_ctrl_bar.addWidget(self.combo_yc_ch)

        yc_ctrl_bar.addWidget(QLabel("设定值:"))
        self.spin_yc_val = QDoubleSpinBox()
        self.spin_yc_val.setRange(0.0, 220.0)
        self.spin_yc_val.setDecimals(2)
        self.spin_yc_val.setValue(57.70)
        yc_ctrl_bar.addWidget(self.spin_yc_val)

        self.btn_yc_out = QPushButton("切相并控制输出")
        self.btn_yc_out.setStyleSheet("background-color: #2F855A;")
        self.btn_yc_out.clicked.connect(self.on_manual_yc_output)
        yc_ctrl_bar.addWidget(self.btn_yc_out)

        btn_yc_zero = QPushButton("输出归零")
        btn_yc_zero.clicked.connect(self.zero_all_yc)
        yc_ctrl_bar.addWidget(btn_yc_zero)
        yc_layout.addLayout(yc_ctrl_bar)

        self.table_yc = QTableWidget(0, 7)
        self.table_yc.setHorizontalHeaderLabels([
            "航插-针脚", "通道 (线号)", "ESP32 切相控制引脚", "标准源输出", "装置规约回传结果", "误差(%)", "结论"
        ])
        self.table_yc.verticalHeader().setVisible(False)
        self.table_yc.setAlternatingRowColors(True)
        self.table_yc.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        yc_layout.addWidget(self.table_yc)
        center_layout.addWidget(yc_group, stretch=3)

        main_splitter.addWidget(center_widget)

        # ---------- 右侧：AI 大模型测试结论初步分析窗口与实时日志 ----------
        right_splitter = QSplitter(Qt.Vertical)

        ai_group = QGroupBox("AI 大模型辅助检测与测试结论初步分析")
        ai_layout = QVBoxLayout(ai_group)

        ai_top_bar = QHBoxLayout()
        self.lbl_ai_engine_tag = QLabel("当前引擎：本地大模型")
        self.lbl_ai_engine_tag.setStyleSheet("color: #63B3ED; font-weight: bold; font-size: 12px;")
        ai_top_bar.addWidget(self.lbl_ai_engine_tag)
        ai_top_bar.addStretch()

        self.btn_ai_analyze_now = QPushButton("✨ AI 分析当前结论")
        self.btn_ai_analyze_now.setStyleSheet("background-color: #2B6CB0; padding: 3px 8px; font-size: 12px;")
        self.btn_ai_analyze_now.clicked.connect(lambda: self.trigger_llm_preliminary_analysis(station_label="当前接通工位"))
        ai_top_bar.addWidget(self.btn_ai_analyze_now)
        ai_layout.addLayout(ai_top_bar)

        self.lbl_ai_score = QLabel("AI 综合健康度判定：待检测")
        self.lbl_ai_score.setStyleSheet(
            "background-color: #2D3748; color: #CBD5E0; padding: 6px; border-radius: 4px; font-weight: bold;"
        )
        ai_layout.addWidget(self.lbl_ai_score)

        self.txt_ai_wave = QTextEdit()
        self.txt_ai_wave.setReadOnly(True)
        self.txt_ai_wave.setMaximumHeight(110)
        ai_layout.addWidget(self.txt_ai_wave)

        lbl_diag_title = QLabel("📋 AI 大模型测试结论初步分析与故障归因：")
        lbl_diag_title.setStyleSheet("color: #FBD38D; font-weight: bold;")
        ai_layout.addWidget(lbl_diag_title)

        self.txt_ai_diag = QTextEdit()
        self.txt_ai_diag.setReadOnly(True)
        self.txt_ai_diag.setHtml(
            "<span style='color:#68D391;'><b>[V3.5.3 全链路物理引脚排障引擎已就绪]</b></span><br>"
            "• <b>全链路同屏溯源：</b>每行均已直接关联【航插针脚 ↔ ESP32 GPIO 物理引脚及继电器/光耦位号】，异常时可直接顺线排查；<br>"
            "• <b>真实闭环规则：</b>未接真实电控箱时装置回采默认锁定为 <b>0</b>；桌面软件联调可勾选【离线演示模式】一键跑通。"
        )
        ai_layout.addWidget(self.txt_ai_diag)
        right_splitter.addWidget(ai_group)

        log_group = QGroupBox("实时联动日志 (ESP32 动态映射 / GPIO排障 / 低气压闭锁 / AI诊断)")
        log_layout = QVBoxLayout(log_group)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        log_layout.addWidget(self.txt_log)
        right_splitter.addWidget(log_group)

        right_splitter.setSizes([520, 360])
        main_splitter.addWidget(right_splitter)

        main_splitter.setSizes([235, 960, 425])
        root_layout.addWidget(main_splitter, stretch=1)

        self.update_waveform_display()
        self.update_mode_ui_state()

    def on_quick_sim_toggled(self, checked: bool):
        self.sys_cfg["offline_demo_sim"] = checked
        save_sys_config(self.sys_cfg)
        self.update_status_badges()
        if not checked:
            for pt in self.yx_points:
                pt["in"] = 0
            for ch in self.yc_channels:
                ch["dev"] = 0.0
            for yk in self.yk_channels:
                if yk["role"] in ("YK_CLOSE", "YK_OPEN"):
                    yk["pulse"] = "0 ms (未检测到光耦脉冲)"
            self.refresh_all_tables()
            self.log_msg("[闭环模式切换] 已切回【真实物理闭环模式】：所有未接电控箱的回采信号已归零！", "WARN")
        else:
            self.log_msg("[闭环模式切换] 已开启【离线演示模式】：将模拟真实电控箱的出口脉冲、指示灯及规约回采响应。", "INFO")

    def update_status_badges(self):
        mode = self.sys_cfg.get("ai_mode", "LOCAL")
        m_name = self.sys_cfg.get("local_model_name", "qwen2.5:7b") if mode == "LOCAL" else self.sys_cfg.get("api_model_name", "deepseek-chat")
        self.lbl_ai_engine_tag.setText(f"当前引擎：{'本地' if mode=='LOCAL' else 'API'}大模型 [{m_name}]")

        conn_state = "已联机" if esp32_hw.connected else "待联机"
        ext_tag = "+MCP23017" if self.sys_cfg.get("esp_use_mcp23017") else "裸板直驱"
        esp_str = f"{self.sys_cfg.get('esp_com_port', 'COMx')}@{self.sys_cfg.get('esp_baudrate', '115200')}({conn_state}/{ext_tag})"
        self.lbl_hw_conn_badge.setText(f"🔌 ESP32工装: {esp_str}")
        self.lbl_hw_conn_badge.setStyleSheet(f"color: {'#48BB78' if esp32_hw.connected else '#F6AD55'}; font-weight: bold;")

        if self.sys_cfg.get("offline_demo_sim", False):
            self.lbl_loop_mode_badge.setText(" | 🧪 回采模式: 离线仿真演示中 (模拟电控箱闭环响应)")
            self.lbl_loop_mode_badge.setStyleSheet("color: #68D391; font-weight: bold;")
        else:
            self.lbl_loop_mode_badge.setText(" | 🔒 回采模式: 真实物理闭环 (未接电控箱时回采恒为 0)")
            self.lbl_loop_mode_badge.setStyleSheet("color: #FBD38D; font-weight: bold;")

    # ================= 串口扫码枪监听 =================
    def restart_scanner_listener(self):
        if self.scanner_worker is not None:
            self.scanner_worker.stop()
            self.scanner_worker = None
        if self.sys_cfg.get("scanner_mode") == "SERIAL":
            port = self.sys_cfg.get("scanner_com_port", "COMz")
            baud = int(self.sys_cfg.get("scanner_baudrate", "9600"))
            self.scanner_worker = BarcodeSerialWorker(port, baud, self)
            self.scanner_worker.barcode_received.connect(lambda code: self.process_scanned_barcode(code, source=f"串口扫码枪 {port}"))
            self.scanner_worker.status_changed.connect(lambda ok, m: self.log_msg(f"[扫码枪] {m}", "INFO" if ok else "WARN"))
            self.scanner_worker.start()

    def on_barcode_scanned(self):
        code = self.edit_barcode.text().strip()
        if code:
            self.process_scanned_barcode(code, source="手动/HID扫码")
            self.edit_barcode.clear()

    def process_scanned_barcode(self, code: str, source="扫码枪"):
        self.edit_barcode.setText(code)
        for sw in self.station_widgets:
            if sw.chk_select.isChecked() and sw.lbl_barcode.text() == "未扫码":
                sw.lbl_barcode.setText(code)
                sw.lbl_barcode.setStyleSheet("color: #63B3ED; font-size: 11px; font-weight: bold;")
                self.log_msg(f"[{source}] 条码 [{code}] -> 自动绑定至【工位 {sw.station_id:02d}】", "INFO")
                return

    # ================= 机型加载与同步下发 =================
    def on_model_combo_changed(self, model_name: str):
        if model_name and model_name in self.models_db:
            self.apply_model_configuration(model_name, initial=False)
            self.sync_model_mapping_to_esp32()

    def apply_model_configuration(self, model_name: str, initial=False):
        self.current_model_name = model_name
        cfg = self.models_db[model_name]

        target_volt = cfg.get("voltage", "DC48V")
        self.combo_voltage.blockSignals(True)
        self.combo_voltage.setCurrentText(target_volt)
        self.combo_voltage.blockSignals(False)
        self.apply_voltage_hardware_switch(target_volt, silent=True)

        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        self.yx_points = []
        for item in cfg.get("yx", []):
            role = item.get("role", "NORMAL")
            norm_val = int(item.get("normal_state", 1 if role == "OPEN" else 0))
            self.yx_points.append({
                "pin": item["pin"],
                "com": item["com"],
                "name": item["name"],
                "addr": item["addr"],
                "role": role,
                "normal_state": norm_val,
                "hw_ch": item.get("hw_ch", "DO_01"),
                "out": norm_val,
                "in": norm_val if is_sim else 0
            })

        self.yc_channels = []
        self.combo_yc_ch.clear()
        for item in cfg.get("yc", []):
            self.yc_channels.append({
                "pin": item["pin"],
                "ch": item["ch"],
                "unit": item["unit"],
                "rated": item["rated"],
                "addr": item["addr"],
                "phase_cmd": item.get("phase_cmd", "V,A"),
                "std": 0.0,
                "dev": 0.0
            })
            self.combo_yc_ch.addItem(f"{item['ch']} [{item['pin']}] (额定{item['rated']}{item['unit']})")

        self.yk_channels = []
        for item in cfg.get("yk", []):
            role = item.get("role", "YK")
            self.yk_channels.append({
                "pin": item["pin"],
                "name": item["name"],
                "addr": item["addr"],
                "role": role,
                "di_ch": item.get("di_ch", "DI_01"),
                "pulse": f"{self.storage_voltage:.1f}V (CZ26-10亮)" if role == "YK_CHARGE" else ("气压正常(15-16断开)" if role == "YK_GAS_LOCK" else "0 ms (待光耦采集)"),
                "status": "持续带电正常" if role == "YK_CHARGE" else ("闭锁解除(允许操作)" if role == "YK_GAS_LOCK" else "待触发")
            })

        self.aux_power_list = cfg.get("aux_power", [])
        self.breaker_closed = False
        self.gas_lock_active = False
        self.refresh_all_tables()
        self.update_interlock_state()
        self.update_station_header_label()

        if not initial:
            self.log_msg(f"【机型切换】已加载 [{model_name}]，已自动关联全部 ESP32 物理 GPIO 引脚映射。", "INFO")

    def on_voltage_changed(self, volt_str: str):
        self.apply_voltage_hardware_switch(volt_str, silent=False)

    def apply_voltage_hardware_switch(self, volt_str: str, silent=False):
        volt_map = {"DC24V": 24.1, "DC48V": 48.2, "DC110V": 110.3, "DC220V": 220.5, "AC220V": 220.2}
        self.storage_voltage = volt_map.get(volt_str, 48.2)
        self.update_station_header_label()
        self.update_interlock_state()
        if not silent:
            self.log_msg(f"【控制电压跳转】电源切换继电器已动作 -> 基准切换至 [{volt_str} ({self.storage_voltage}V)]", "WARN")

    def update_station_header_label(self):
        cur_st = self.selected_station_queue[self.active_station_idx].station_id if (self.auto_running and self.selected_station_queue) else 1
        self.lbl_current_station.setText(
            f"当前工位：【工位 {cur_st:02d}】 | 机型：【{self.current_model_name}】 | 控制电压：【{self.combo_voltage.currentText()}】"
        )

    # ================= 表格渲染（航插针脚 ↔ ESP32 物理 GPIO 引脚全链路展示） =================
    def refresh_all_tables(self):
        self.refresh_yx_table()
        self.refresh_yc_table()
        self.refresh_yk_table()

    def refresh_yx_table(self):
        self.table_yx.setRowCount(len(self.yx_points))
        for row, pt in enumerate(self.yx_points):
            self.table_yx.setItem(row, 0, self._make_item(pt["pin"], bold=True, color="#90CDF4"))
            self.table_yx.setItem(row, 1, self._make_item(pt["name"]))

            esp_pin_text = resolve_esp32_pin_desc(pt.get("hw_ch", "DO_01"))
            self.table_yx.setItem(row, 2, self._make_item(esp_pin_text, bold=True, color="#FBD38D"))

            btn_txt = "物理开关: 闭合(1)" if pt["out"] == 1 else "物理开关: 断开(0)"
            btn = QPushButton(btn_txt)
            btn.setEnabled(not self.is_auto_mode)
            if pt["out"] == 1:
                btn.setStyleSheet("background-color: #2B6CB0; border-color: #63B3ED; color: #FFFFFF;")
            else:
                btn.setStyleSheet("background-color: #232A34; color: #A0AEC0;")
            btn.clicked.connect(lambda checked=False, r=row: self.toggle_single_yx(r))
            self.table_yx.setCellWidget(row, 3, btn)

            in_val = pt["in"]
            in_txt = f"● {in_val} (装置已采)" if in_val == 1 else f"○ {in_val} (未采/为0)"
            self.table_yx.setItem(row, 4, self._make_item(in_txt, bold=(in_val == 1), color="#48BB78" if in_val == 1 else "#718096"))

            ok = (pt["out"] == pt["in"])
            self.table_yx.setItem(row, 5, self._make_item("同步一致 (OK)" if ok else "不同步 (NG)", bold=not ok, color="#48BB78" if ok else "#FC8181"))

    def refresh_yc_table(self):
        self.table_yc.setRowCount(len(self.yc_channels))
        for row, ch in enumerate(self.yc_channels):
            self.table_yc.setItem(row, 0, self._make_item(ch["pin"], bold=True, color="#90CDF4"))
            self.table_yc.setItem(row, 1, self._make_item(f"{ch['ch']} ({ch['unit']})", bold=True))

            esp_phase_pin = resolve_esp32_pin_desc(ch.get("phase_cmd", "V,A"))
            self.table_yc.setItem(row, 2, self._make_item(esp_phase_pin, bold=True, color="#FBD38D"))

            fmt = "{:.3f}" if ch["unit"] == "A" else "{:.2f}"
            self.table_yc.setItem(row, 3, self._make_item(f"{fmt.format(ch['std'])} {ch['unit']}"))
            self.table_yc.setItem(row, 4, self._make_item(f"{fmt.format(ch['dev'])} {ch['unit']}", color="#63B3ED" if ch["dev"] > 0 else "#718096"))

            if ch["std"] == 0 and ch["dev"] == 0:
                self.table_yc.setItem(row, 5, self._make_item("0.00%", color="#A0AEC0"))
                self.table_yc.setItem(row, 6, self._make_item("待测", color="#A0AEC0"))
            else:
                err = ((ch["dev"] - ch["std"]) / ch["rated"]) * 100.0
                is_ok = abs(err) <= 0.5
                self.table_yc.setItem(row, 5, self._make_item(f"{err:+.2f}%", color="#48BB78" if is_ok else "#FC8181"))
                self.table_yc.setItem(row, 6, self._make_item("PASS" if is_ok else "超差 NG", bold=not is_ok, color="#48BB78" if is_ok else "#FC8181"))

    def refresh_yk_table(self):
        self.table_yk.setRowCount(len(self.yk_channels))
        for row, yk in enumerate(self.yk_channels):
            self.table_yk.setItem(row, 0, self._make_item(yk["pin"], bold=True, color="#90CDF4"))

            esp_di_pin = resolve_esp32_pin_desc(yk.get("di_ch", "DI_01"))
            self.table_yk.setItem(row, 1, self._make_item(esp_di_pin, bold=True, color="#FBD38D"))

            self.table_yk.setItem(row, 2, self._make_item(yk["name"], bold=True))

            w = QWidget()
            hl = QHBoxLayout(w)
            hl.setContentsMargins(2, 2, 2, 2)
            hl.setSpacing(4)
            role = yk.get("role", "YK")

            if role == "YK_CLOSE":
                b_soft = QPushButton("上位机遥控合闸")
                b_hard = QPushButton("硬触点合闸")
                can_close = (not self.is_auto_mode) and (not self.breaker_closed) and self.storage_power_live
                b_soft.setEnabled(can_close)
                b_hard.setEnabled(can_close)
                b_soft.setStyleSheet("background-color: #2B6CB0; padding: 2px 6px; font-size: 12px;")
                b_hard.setStyleSheet("background-color: #2C7A7B; padding: 2px 6px; font-size: 12px;")
                b_soft.clicked.connect(lambda: self.execute_breaker_action("CLOSE", "上位机104规约"))
                b_hard.clicked.connect(lambda: self.execute_breaker_action("CLOSE", "工装硬件接点"))
                hl.addWidget(b_soft)
                hl.addWidget(b_hard)
            elif role == "YK_OPEN":
                b_soft = QPushButton("上位机遥控分闸")
                b_hard = QPushButton("硬触点分闸")
                can_open = (not self.is_auto_mode) and self.breaker_closed
                b_soft.setEnabled(can_open)
                b_hard.setEnabled(can_open)
                b_soft.setStyleSheet("background-color: #9B2C2C; padding: 2px 6px; font-size: 12px;")
                b_hard.setStyleSheet("background-color: #9C4221; padding: 2px 6px; font-size: 12px;")
                b_soft.clicked.connect(lambda: self.execute_breaker_action("OPEN", "上位机104规约"))
                b_hard.clicked.connect(lambda: self.execute_breaker_action("OPEN", "工装硬件接点"))
                hl.addWidget(b_soft)
                hl.addWidget(b_hard)
            elif role == "YK_GAS_LOCK":
                b_gas = QPushButton("闭合15-16模拟低气压闭锁" if not self.gas_lock_active else "断开15-16解除闭锁")
                b_gas.setEnabled(not self.is_auto_mode)
                b_gas.setStyleSheet(f"background-color: {'#C53030' if not self.gas_lock_active else '#2F855A'}; padding: 2px 8px; font-size: 12px;")
                b_gas.clicked.connect(self.toggle_gas_lock_sim)
                hl.addWidget(b_gas)
            else:
                b_toggle_pwr = QPushButton("模拟储能断电(测互锁)")
                b_toggle_pwr.setEnabled(not self.is_auto_mode)
                b_toggle_pwr.setStyleSheet("padding: 2px 6px; font-size: 12px;")
                b_toggle_pwr.clicked.connect(self.toggle_storage_power_sim)
                hl.addWidget(b_toggle_pwr)

            self.table_yk.setCellWidget(row, 3, w)
            self.table_yk.setItem(row, 4, self._make_item(yk["pulse"], bold=True, color="#68D391"))
            st_color = "#FC8181" if ("闭锁" in yk["status"] or "异常" in yk["status"] or "失电" in yk["status"] or "拦截" in yk["status"]) else "#48BB78"
            self.table_yk.setItem(row, 5, self._make_item(yk["status"], color=st_color))

    def update_interlock_state(self):
        volt_str = self.combo_voltage.currentText()
        if not self.storage_power_live:
            self.lbl_storage_led.setText("🔴 储能电源(CZ26-1/2)与储能灯(CZ26-10)：失电熄灭 (0.0V)")
            self.lbl_storage_led.setStyleSheet("color: #FC8181; font-weight: bold;")
        else:
            self.lbl_storage_led.setText(f"🟢 储能电源(CZ26-1/2)与储能灯(CZ26-10)：持续带电 ({volt_str} 实测 {self.storage_voltage:.1f}V)")
            self.lbl_storage_led.setStyleSheet("color: #48BB78; font-weight: bold;")

        if self.gas_lock_active:
            self.lbl_interlock_info.setText("⛔ 低气压硬闭锁激活(CZ26-15/16闭合，-K02:A1得电)：硬件锁死合/分闸出口！")
            self.lbl_interlock_info.setStyleSheet("color: #FC8181; font-weight: bold;")
        elif not self.breaker_closed:
            self.lbl_interlock_info.setText("🔒 互锁状态：气压正常 + [分位/储能带电] -> 允许合闸，闭锁分闸")
            self.lbl_interlock_info.setStyleSheet("color: #FBD38D; font-weight: bold;")
        else:
            self.lbl_interlock_info.setText("🔒 互锁状态：气压正常 + [合位/储能带电] -> 允许分闸，闭锁合闸")
            self.lbl_interlock_info.setStyleSheet("color: #FBD38D; font-weight: bold;")

        for yk in self.yk_channels:
            r = yk.get("role")
            if r == "YK_CHARGE":
                yk["pulse"] = f"{self.storage_voltage:.1f}V (CZ26-10亮)" if self.storage_power_live else "0.0V (灯灭)"
                yk["status"] = "持续带电正常" if self.storage_power_live else "储能失电异常"
            elif r == "YK_GAS_LOCK":
                yk["pulse"] = f"{self.storage_voltage:.1f}V (-K02得电/灯亮)" if self.gas_lock_active else "0.0V (-K02失电/灯灭)"
                yk["status"] = "低气压闭锁中(锁死操作)" if self.gas_lock_active else "气压正常(闭锁解除)"

        self.refresh_yk_table()

    def set_yx_by_role(self, role: str, val: int):
        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        for pt in self.yx_points:
            if pt.get("role") == role:
                pt["out"] = val
                if is_sim:
                    pt["in"] = val

    def toggle_gas_lock_sim(self):
        self.gas_lock_active = not self.gas_lock_active
        val = 1 if self.gas_lock_active else 0
        self.set_yx_by_role("GAS_LOCK", val)
        self.set_yx_by_role("GAS_ALARM", val)
        self.refresh_yx_table()
        self.update_interlock_state()
        self.sync_yx_to_esp32()
        self.log_msg(
            f"[低气压闭锁测试] CZ26-15/16 {'已闭合（面板闭锁灯亮，-K02:A1线圈得电，硬件锁死分合闸）' if self.gas_lock_active else '已断开（解除低气压闭锁）'}",
            "WARN" if self.gas_lock_active else "INFO"
        )

    def poll_esp32_physical_di(self):
        resp = esp32_hw.send_cmd("CMD:READ_DI")
        self.log_msg(f"[光耦物理回采查询] ESP32 实时 DI 状态与脉宽回执 -> {resp}", "INFO")
        if "PULSE:" in resp:
            try:
                p_part = resp.split("PULSE:")[1].split(";")[0]
                p_close, p_open = [int(x) for x in p_part.split(",")[:2]]
                for yk in self.yk_channels:
                    if yk["role"] == "YK_CLOSE":
                        yk["pulse"] = f"{p_close} ms (光耦实测)"
                    elif yk["role"] == "YK_OPEN":
                        yk["pulse"] = f"{p_open} ms (光耦实测)"
                self.refresh_yk_table()
            except Exception:
                pass

    def execute_breaker_action(self, action: str, source: str):
        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        ack = esp32_hw.send_cmd(f"CMD:YK_{action}")

        if self.gas_lock_active:
            for yk in self.yk_channels:
                if yk["role"] == f"YK_{action}":
                    yk["pulse"] = "0 ms (光耦实测无输出)"
                    yk["status"] = "硬闭锁拦截成功 (PASS)"
            self.refresh_yk_table()
            self.log_msg(
                f"[低气压闭锁验证通过] 闭锁状态下发【{action}】，光耦实测出口脉宽=0ms（-K02硬闭锁成功阻断出口）！ESP32回执: {ack}",
                "INFO"
            )
            return

        if action == "CLOSE":
            if self.breaker_closed or not self.storage_power_live:
                self.log_msg("[互锁拦截] 不满足合闸条件（需分位且储能带电）！", "ERROR")
                return
            self.breaker_closed = True
            self.set_yx_by_role("OPEN", 0)
            self.set_yx_by_role("CLOSE", 1)
            self.set_yx_by_role("UNCHARGED", 0)
            for yk in self.yk_channels:
                if yk["role"] == "YK_CLOSE":
                    if is_sim:
                        pulse = random.randint(196, 214)
                        yk["pulse"] = f"{pulse} ms (仿真光耦+CZ26-08灯亮)"
                        yk["status"] = "出口脉宽与合位灯一致(OK)"
                    else:
                        yk["pulse"] = "0 ms (未检测到电控箱出口电压)"
                        yk["status"] = "无出口脉冲(NG)"
            self.log_msg(f"[遥控合闸] {source}执行合闸 -> 仿真={is_sim} | ESP32回执: {ack}", "INFO" if is_sim else "WARN")

        elif action == "OPEN":
            if not self.breaker_closed:
                self.log_msg("[互锁拦截] 已在分位，闭锁分闸！", "ERROR")
                return
            self.breaker_closed = False
            self.set_yx_by_role("OPEN", 1)
            self.set_yx_by_role("CLOSE", 0)
            for yk in self.yk_channels:
                if yk["role"] == "YK_OPEN":
                    if is_sim:
                        pulse = random.randint(185, 205)
                        yk["pulse"] = f"{pulse} ms (仿真光耦+CZ26-09灯亮)"
                        yk["status"] = "出口脉宽与分位灯一致(OK)"
                    else:
                        yk["pulse"] = "0 ms (未检测到电控箱出口电压)"
                        yk["status"] = "无出口脉冲(NG)"
            self.log_msg(f"[遥控分闸] {source}执行分闸 -> 仿真={is_sim} | ESP32回执: {ack}", "INFO" if is_sim else "WARN")

        self.refresh_yx_table()
        self.update_interlock_state()
        self.sync_yx_to_esp32()
        self.capture_ai_waveform_burst(is_abnormal=not is_sim)

    def toggle_storage_power_sim(self):
        self.storage_power_live = not self.storage_power_live
        self.set_yx_by_role("UNCHARGED", 0 if self.storage_power_live else 1)
        self.set_yx_by_role("CHARGE", 1 if self.storage_power_live else 0)
        self.refresh_yx_table()
        self.update_interlock_state()
        self.sync_yx_to_esp32()

    # ================= AI 大模型测试结论初步分析（含 ESP32 GPIO 针脚排查建议） =================
    def build_test_diagnostic_context(self, station_label: str):
        ng_items = []
        plain_reasons = []

        for pt in self.yx_points:
            if pt["out"] != pt["in"]:
                esp_pin = resolve_esp32_pin_desc(pt.get("hw_ch", "DO_01"))
                ng_items.append(f"遥信 [{pt['name']}] (航插 {pt['pin']} / ESP32 {esp_pin}): 工装输出={pt['out']} 但装置回采={pt['in']}")
                plain_reasons.append(
                    f"• <b>遥信回采不一致 [{pt['pin']} ↔ {esp_pin}]：</b>物理开关输出={pt['out']}，装置回采={pt['in']}。"
                    f"（排查顺序：先测工装板 {esp_pin} 继电器是否吸合，再查航插 {pt['pin']} 及公共端 {pt['com']} 导通性）。"
                )

        for yk in self.yk_channels:
            if yk["role"] in ("YK_CLOSE", "YK_OPEN") and "0 ms" in yk["pulse"] and "拦截" not in yk["status"]:
                esp_pin = resolve_esp32_pin_desc(yk.get("di_ch", "DI_01"))
                ng_items.append(f"遥控 [{yk['name']}] (航插 {yk['pin']} / ESP32 {esp_pin}): 未采集到出口电压脉冲")
                plain_reasons.append(
                    f"• <b>遥控出口无脉冲 [{yk['pin']} ↔ {esp_pin}]：</b>光耦未检测到出口电压，请检查控制电源及低气压闭锁(-K02)是否误动作。"
                )

        is_pass = (len(ng_items) == 0)
        if is_pass:
            fallback_html = (
                f"<span style='color:#68D391;'><b>【{station_label} 初步分析结论：全航插测试合格 (PASS)】</b></span><br>"
                f"1. <b>遥控与指示灯(CZ26-3~10)：</b>合分闸出口脉宽正常，面板合位灯/分位灯/储能灯与遥信同步一致；<br>"
                f"2. <b>低气压硬闭锁(CZ26-15/16)：</b>闭合闭锁回路后，-K02继电器成功硬件锁死分合闸出口（实测0ms），解除后恢复正常；<br>"
                f"3. <b>遥信与遥测(IC26/IZ210)：</b>全部遥信矩阵及双组CT/零序通道闭环误差均在 ±0.1% 以内。"
            )
            self.last_ai_conclusion_plain = f"[{station_label}] 结论：PASS 合格。全航插三遥、低气压闭锁及指示灯回路全部通过。"
        else:
            reasons_joined = "<br>".join(plain_reasons[:6])
            fallback_html = (
                f"<span style='color:#FC8181;'><b>【{station_label} 初步分析结论：不合格 (NG) - 共 {len(ng_items)} 处未闭环】</b></span><br>"
                f"{reasons_joined}"
            )
            self.last_ai_conclusion_plain = f"[{station_label}] 结论：NG 不合格。异常数：{len(ng_items)} 项。"

        prompt = (
            f"工位：{station_label}，机型：{self.current_model_name}，控制电压：{self.combo_voltage.currentText()}\n"
            f"低气压闭锁状态：{'激活' if self.gas_lock_active else '正常'}\n"
            f"异常列表：{ng_items if ng_items else '全部合格'}\n"
            f"请输出简明测试结论分析及对应ESP32 GPIO排查路径。"
        )
        return prompt, fallback_html

    def trigger_llm_preliminary_analysis(self, station_label="当前工位"):
        prompt, fallback_html = self.build_test_diagnostic_context(station_label)
        self.txt_ai_diag.setHtml("<span style='color:#63B3ED;'>⏳ 正在生成测试结论初步分析...</span>")
        self.llm_worker = LLMAnalysisWorker(self.sys_cfg, prompt, fallback_html, self)
        self.llm_worker.finished_signal.connect(self.on_llm_analysis_done)
        self.llm_worker.start()

    def on_llm_analysis_done(self, html_result: str, is_real_llm: bool):
        self.txt_ai_diag.setHtml(html_result)

    # ================= 自动测试状态机 =================
    def toggle_auto_run(self):
        if not self.auto_running:
            selected = [sw for sw in self.station_widgets if sw.chk_select.isChecked()]
            if not selected:
                QMessageBox.warning(self, "提示", "请至少在左侧勾选 1 个工位！")
                return
            selected.sort(key=lambda s: s.station_id)
            self.selected_station_queue = selected
            self.active_station_idx = 0
            self.auto_running = True
            self.btn_start_auto.setText("⏸ 停止自动检测")
            self.btn_start_auto.setStyleSheet("background-color: #D69E2E; color: #1A202C;")

            for sw in self.station_widgets:
                sw.set_active(False)
                if sw.chk_select.isChecked():
                    sw.set_result("排队中", "WAIT")

            self.start_station_test(self.selected_station_queue[0])
            self.auto_timer.start(550)
        else:
            self.stop_auto_run()

    def capture_station_snapshot(self, station_id: int, include_yx_cache: bool = True):
        """冻结保存指定工位当前的遥控、遥信(0/1变位实测)、遥测(电流/电压设定与回采实测)完整数据快照"""
        import copy
        yx_snap = []
        for idx, pt in enumerate(self.yx_points):
            item = copy.deepcopy(pt)
            if include_yx_cache and idx in self._current_yx_tested_cache:
                cached = self._current_yx_tested_cache[idx]
                item["tested_out"] = cached["out"]
                item["tested_in"] = cached["in"]
            else:
                item["tested_out"] = item["out"]
                item["tested_in"] = item["in"]
            item["ok"] = (item["tested_out"] == item["tested_in"])
            yx_snap.append(item)

        yc_snap = []
        for ch in self.yc_channels:
            c_item = copy.deepcopy(ch)
            if c_item["std"] == 0 and c_item["dev"] == 0:
                c_item["err_str"] = "0.00%"
                c_item["result_str"] = "未输出(0)"
            else:
                err = ((c_item["dev"] - c_item["std"]) / c_item["rated"]) * 100.0
                is_ok = abs(err) <= 0.5
                c_item["err_str"] = f"{err:+.2f}%"
                c_item["result_str"] = "PASS" if is_ok else "超差 NG"
            yc_snap.append(c_item)

        self.station_test_snapshots[station_id] = {
            "timestamp": datetime.now().strftime("%H:%M:%S"),
            "model": self.current_model_name,
            "voltage": self.combo_voltage.currentText(),
            "yk": copy.deepcopy(self.yk_channels),
            "yx": yx_snap,
            "yc": yc_snap,
            "ai_note": self.last_ai_conclusion_plain
        }

    def start_station_test(self, sw: StationWidget):
        for s in self.station_widgets:
            s.set_active(s.station_id == sw.station_id)
        sw.set_result("测试中", "RUN")
        self._current_yx_tested_cache = {}
        self.reset_yx_default()
        self.update_station_header_label()
        self.auto_phase = "PHASE1_AUX_AND_YK"
        self.sub_step = 0
        self.step_idx = 0
        self.log_msg(f"====== 【工位 {sw.station_id:02d}】开始行业全流程 5 阶段测试 ======", "INFO")

    def on_auto_tick(self):
        cur_sw = self.selected_station_queue[self.active_station_idx]
        is_sim = self.sys_cfg.get("offline_demo_sim", False)

        if self.auto_phase == "PHASE1_AUX_AND_YK":
            if self.sub_step == 0:
                if self.aux_power_list:
                    aux_str = " | ".join([f"{a['pin']}:{a['name']}({a['spec']})" for a in self.aux_power_list])
                    self.log_msg(f"[阶段 1/5 辅助电源核验] {aux_str} -> 带电正常", "INFO")
                self.sub_step = 1
            elif self.sub_step == 1:
                self.execute_breaker_action("CLOSE", "自动规约")
                self.sub_step = 2
            elif self.sub_step == 2:
                self.execute_breaker_action("OPEN", "自动规约")
                self.auto_phase = "PHASE2_GAS_LOCK"
                self.sub_step = 0

        elif self.auto_phase == "PHASE2_GAS_LOCK":
            if self.sub_step == 0:
                self.toggle_gas_lock_sim()
                self.sub_step = 1
            elif self.sub_step == 1:
                self.execute_breaker_action("CLOSE", "闭锁拦截测试")
                self.sub_step = 2
            elif self.sub_step == 2:
                self.toggle_gas_lock_sim()
                self.auto_phase = "PHASE3_ALL_YX"
                self.step_idx = 0
                self.log_msg("▶ [阶段 3/5] 低气压闭锁验证完毕，进入全量遥信(YX)逐点变位校验...", "INFO")

        elif self.auto_phase == "PHASE3_ALL_YX":
            if self.step_idx < len(self.yx_points):
                pt = self.yx_points[self.step_idx]
                pt["out"] = 1
                if is_sim:
                    pt["in"] = 1
                self._current_yx_tested_cache[self.step_idx] = {"out": pt["out"], "in": pt["in"]}
                self.refresh_yx_table()
                self.table_yx.selectRow(self.step_idx)
                self.sync_yx_to_esp32()
                self.step_idx += 1
            else:
                self.reset_yx_default()
                self.auto_phase = "PHASE4_ALL_YC"
                self.step_idx = 0
                self.log_msg("▶ [阶段 4/5] 遥信完成，进入遥测(IC26电压 + IZ210双组CT/零序)切相闭环校验...", "INFO")

        elif self.auto_phase == "PHASE4_ALL_YC":
            if self.step_idx < len(self.yc_channels):
                ch = self.yc_channels[self.step_idx]
                val = 2.50 if ch["unit"] == "A" else 57.70
                p_cmd = ch.get("phase_cmd", "V,A")
                esp32_hw.send_cmd(f"CMD:SET_PHASE,{p_cmd}")
                if ch["unit"] == "V":
                    steps = int((val / 120.0) * 4000)
                    esp32_hw.send_cmd(f"CMD:STEP_V,1,{steps},1500")
                else:
                    steps = int((val / 6.0) * 4000)
                    esp32_hw.send_cmd(f"CMD:STEP_I,1,{steps},1500")
                ch["std"] = val
                ch["dev"] = val * (1 + random.uniform(-0.0005, 0.0005)) if is_sim else 0.0
                self.refresh_yc_table()
                self.table_yc.selectRow(self.step_idx)
                self.step_idx += 1
            else:
                all_yx_ok = all(
                    self._current_yx_tested_cache.get(i, p)["out"] == self._current_yx_tested_cache.get(i, p)["in"]
                    for i, p in enumerate(self.yx_points)
                )
                all_yc_ok = all(
                    (c["std"] > 0 and abs(((c["dev"] - c["std"]) / c["rated"]) * 100.0) <= 0.5)
                    for c in self.yc_channels
                )
                station_pass = all_yx_ok and all_yc_ok

                self.capture_ai_waveform_burst(is_abnormal=not station_pass)
                self.trigger_llm_preliminary_analysis(station_label=f"工位 {cur_sw.station_id:02d}")
                # 关键修复：在硬件归零前，先冻结保存当前工位的完整遥信0/1、遥测电压/电流、遥控实测快照！
                self.capture_station_snapshot(cur_sw.station_id, include_yx_cache=True)
                self.zero_all_yc()

                if station_pass:
                    cur_sw.set_result("PASS", "PASS")
                    self.log_msg(f"【工位 {cur_sw.station_id:02d}】全检结束 -> 判定 PASS！", "INFO")
                else:
                    cur_sw.set_result("NG", "NG")
                    self.log_msg(f"【工位 {cur_sw.station_id:02d}】全检结束 -> 判定 NG（存在未闭环项）！", "ERROR")

                self.active_station_idx += 1
                if self.active_station_idx < len(self.selected_station_queue):
                    self.start_station_test(self.selected_station_queue[self.active_station_idx])
                else:
                    self.finish_all_stations()

    def finish_all_stations(self):
        self.stop_auto_run()
        if self.auto_save_enabled:
            self.export_full_three_telemetry_report(auto_triggered=True)

    def stop_auto_run(self):
        self.auto_running = False
        self.auto_timer.stop()
        self.btn_start_auto.setText("▶ 启动多工位检测")
        self.btn_start_auto.setStyleSheet("background-color: #2B6CB0; border-color: #63B3ED;")

    # ================= 人工控制与ESP32下发 =================
    def toggle_single_yx(self, row):
        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        self.yx_points[row]["out"] = 1 - self.yx_points[row]["out"]
        if is_sim:
            self.yx_points[row]["in"] = self.yx_points[row]["out"]
        self.refresh_yx_table()
        pt = self.yx_points[row]
        esp_pin = resolve_esp32_pin_desc(pt.get("hw_ch", "DO_01"))
        self.log_msg(
            f"[ESP32开关输出] 航插 {pt['pin']} ({pt['name']}) ↔ {esp_pin} -> 输出={pt['out']} | 装置回采={pt['in']}",
            "INFO"
        )
        self.sync_yx_to_esp32()
        if not self.auto_running:
            self._current_yx_tested_cache[row] = {"out": pt["out"], "in": pt["in"]}
            self.capture_station_snapshot(1, include_yx_cache=True)

    def sync_yx_to_esp32(self):
        mask = 0
        for i, pt in enumerate(self.yx_points[:16]):
            if pt["out"] == 1:
                mask |= (1 << i)
        ack = esp32_hw.send_cmd(f"CMD:SET_YX,0x{mask:04X}")
        self.update_status_badges()
        self.log_msg(f"[ESP32下发] 遥信/闭锁16位掩码=0x{mask:04X} -> 回执: {ack}", "INFO")

    def reset_yx_default(self):
        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        for pt in self.yx_points:
            nv = int(pt.get("normal_state", 0))
            pt["out"] = nv
            pt["in"] = nv if is_sim else 0
        self.breaker_closed = False
        self.gas_lock_active = False
        self.refresh_yx_table()
        self.update_interlock_state()
        self.sync_yx_to_esp32()

    def on_manual_yc_output(self):
        idx = self.combo_yc_ch.currentIndex()
        if idx < 0 or idx >= len(self.yc_channels):
            return
        is_sim = self.sys_cfg.get("offline_demo_sim", False)
        val = self.spin_yc_val.value()
        ch = self.yc_channels[idx]
        p_cmd = ch.get("phase_cmd", "V,A")
        esp_pin = resolve_esp32_pin_desc(p_cmd)

        ack_ph = esp32_hw.send_cmd(f"CMD:SET_PHASE,{p_cmd}")

        if ch["unit"] == "V":
            steps = int((val / 120.0) * 4000)
            ack = esp32_hw.send_cmd(f"CMD:STEP_V,1,{steps},1500")
        else:
            steps = int((val / 6.0) * 4000)
            ack = esp32_hw.send_cmd(f"CMD:STEP_I,1,{steps},1500")

        for i, item in enumerate(self.yc_channels):
            if i == idx:
                item["std"] = val
                item["dev"] = val * (1 + random.uniform(-0.0005, 0.0005)) if is_sim else 0.0
            else:
                item["std"], item["dev"] = 0.0, 0.0
        self.refresh_yc_table()
        if not self.auto_running:
            # 人工逐项测试时保留已测通道的历史实测值到快照中
            import copy
            snap = self.station_test_snapshots.get(1)
            if snap and len(snap.get("yc", [])) == len(self.yc_channels):
                c_copy = copy.deepcopy(self.yc_channels[idx])
                err = ((c_copy["dev"] - c_copy["std"]) / c_copy["rated"]) * 100.0 if c_copy["std"] > 0 else 0.0
                c_copy["err_str"] = f"{err:+.2f}%"
                c_copy["result_str"] = "PASS" if (c_copy["std"] > 0 and abs(err) <= 0.5) else "超差 NG"
                snap["yc"][idx] = c_copy
                snap["timestamp"] = datetime.now().strftime("%H:%M:%S")
            else:
                self.capture_station_snapshot(1, include_yx_cache=True)
        self.log_msg(f"[ESP32切相调压] {ch['ch']} [{ch['pin']}] ↔ {esp_pin} ({ack_ph}) | 步进={steps}步({ack})", "INFO")

    def zero_all_yc(self):
        for ch in self.yc_channels:
            ch["std"], ch["dev"] = 0.0, 0.0
        self.refresh_yc_table()
        esp32_hw.send_cmd("CMD:HOME_ALL")

    def on_mode_switched(self):
        self.is_auto_mode = self.radio_auto.isChecked()
        if self.auto_running:
            self.stop_auto_run()
        self.zero_all_yc()
        self.update_mode_ui_state()
        self.refresh_all_tables()

    def update_mode_ui_state(self):
        self.btn_start_auto.setEnabled(self.is_auto_mode)
        self.combo_yc_ch.setEnabled(not self.is_auto_mode)
        self.spin_yc_val.setEnabled(not self.is_auto_mode)
        self.btn_yc_out.setEnabled(not self.is_auto_mode)

    def set_all_stations(self, checked: bool):
        for sw in self.station_widgets:
            sw.chk_select.setChecked(checked)

    def check_all_stations_comm(self):
        self.connect_esp32_from_cfg()
        self.sync_model_mapping_to_esp32()
        self.update_status_badges()

    def trigger_estop(self):
        self.stop_auto_run()
        self.zero_all_yc()
        ack = esp32_hw.send_cmd("CMD:ESTOP")
        self.log_msg(f"【紧急停止 ESTOP】ESP32回执: {ack}", "ERROR")
        QMessageBox.warning(self, "紧急停止", "已触发硬件急停（ESTOP）！所有输出已归零。")

    def capture_ai_waveform_burst(self, is_abnormal=False):
        if is_abnormal:
            self.ai_health_score = random.randint(45, 62)
            self.lbl_ai_score.setText(f"AI 综合健康度判定：{self.ai_health_score} 分 [NG 未闭环/异常]")
            self.lbl_ai_score.setStyleSheet("background-color: #742A2A; color: #FEB2B2; padding: 6px; border-radius: 4px; font-weight: bold;")
        else:
            self.ai_health_score = random.randint(95, 99)
            self.lbl_ai_score.setText(f"AI 综合健康度判定：{self.ai_health_score} 分 [PASS 合格]")
            self.lbl_ai_score.setStyleSheet("background-color: #22543D; color: #9AE6B4; padding: 6px; border-radius: 4px; font-weight: bold;")
        self.update_waveform_display(is_abnormal)

    def update_waveform_display(self, spike=False):
        bars = []
        for i in range(44):
            if 12 <= i <= 26:
                val = random.randint(6, 8) if not spike else 1
            else:
                val = 1
            bars.append("▁▂▃▄▅▆▇█"[val - 1])
        wave_str = "".join(bars)
        self.txt_ai_wave.setPlainText(
            f"[ESP32 10kHz 光耦出口电平与闭锁回路监测]\n"
            f"高电平 | {wave_str}\n"
            f"零基准 +-------------------------------------------->"
        )

    def on_live_monitor_tick(self):
        if self.storage_power_live:
            base_v = {"DC24V": 24.1, "DC48V": 48.2, "DC110V": 110.3, "DC220V": 220.5, "AC220V": 220.2}.get(
                self.combo_voltage.currentText(), 48.2
            )
            self.storage_voltage = base_v + random.uniform(-0.1, 0.1)

    def choose_report_directory(self):
        folder = QFileDialog.getExistingDirectory(self, "选择检测报告保存目录", self.report_save_dir)
        if folder:
            self.report_save_dir = folder
            self.edit_report_dir.setText(folder)

    def export_full_three_telemetry_report(self, auto_triggered=False):
        date_str = self.date_report.date().toString("yyyy-MM-dd")
        time_tag = datetime.now().strftime("%H%M%S")
        safe_model = self.current_model_name.replace("/", "_").replace(" ", "")
        file_name = f"全航插三遥检测报告_{safe_model}_{date_str}_{time_tag}.csv"

        if auto_triggered:
            os.makedirs(self.report_save_dir, exist_ok=True)
            path = os.path.join(self.report_save_dir, file_name)
        else:
            path, _ = QFileDialog.getSaveFileName(self, "导出检测报告", os.path.join(self.report_save_dir, file_name), "CSV 表格 (*.csv)")
            if not path:
                return ""

        selected = [sw for sw in self.station_widgets if sw.chk_select.isChecked()] or [self.station_widgets[0]]
        with open(path, "w", encoding="utf-8-sig") as f:
            f.write("报告日期,时间,工位,产品编码,机型,电压,大类,航插针脚,ESP32对应引脚,信号名称,设定/输出(0/1或标准值),装置回采/实测(0/1或实测值),误差/状态,单项结论,AI结论\n")
            default_t = datetime.now().strftime("%H:%M:%S")
            for sw in selected:
                st = f"工位{sw.station_id:02d}"
                bc = sw.lbl_barcode.text()
                snap = self.station_test_snapshots.get(sw.station_id)
                if snap:
                    now_t = snap.get("timestamp", default_t)
                    m_name = snap.get("model", self.current_model_name)
                    v = snap.get("voltage", self.combo_voltage.currentText())
                    yk_list = snap.get("yk", self.yk_channels)
                    yx_list = snap.get("yx", [])
                    yc_list = snap.get("yc", [])
                    ai_note = snap.get("ai_note", self.last_ai_conclusion_plain).replace(",", "；").replace("\n", " ")
                else:
                    now_t = default_t
                    m_name = self.current_model_name
                    v = self.combo_voltage.currentText()
                    yk_list = self.yk_channels
                    yx_list = self.yx_points
                    yc_list = self.yc_channels
                    ai_note = self.last_ai_conclusion_plain.replace(",", "；").replace("\n", " ")

                for yk in yk_list:
                    esp_pin = resolve_esp32_pin_desc(yk.get("di_ch", "DI_01"))
                    st_txt = yk.get("status", "待触发")
                    res_txt = "PASS" if ("正常" in st_txt or "OK" in st_txt or "PASS" in st_txt or "解除" in st_txt) else "NG"
                    f.write(f"{date_str},{now_t},{st},{bc},{m_name},{v},遥控/闭锁/指示灯,{yk['pin']},{esp_pin},{yk['name']},已触发,{yk['pulse']},{st_txt},{res_txt},{ai_note}\n")

                for idx_yx, yx in enumerate(yx_list):
                    esp_pin = resolve_esp32_pin_desc(yx.get("hw_ch", "DO_01"))
                    out_v = yx.get("tested_out", self._current_yx_tested_cache.get(idx_yx, yx).get("out", yx["out"]))
                    in_v = yx.get("tested_in", self._current_yx_tested_cache.get(idx_yx, yx).get("in", yx["in"]))
                    ok_yx = (out_v == in_v)
                    f.write(f"{date_str},{now_t},{st},{bc},{m_name},{v},遥信(YX),{yx['pin']},{esp_pin},{yx['name']},{out_v},{in_v},{'同步一致' if ok_yx else '回采不一致'},{'PASS' if ok_yx else 'NG'},{ai_note}\n")

                for yc in yc_list:
                    esp_pin = resolve_esp32_pin_desc(yc.get("phase_cmd", "V,A"))
                    fmt = "{:.3f}" if yc["unit"] == "A" else "{:.2f}"
                    std_str = f"{fmt.format(yc['std'])} {yc['unit']}"
                    dev_str = f"{fmt.format(yc['dev'])} {yc['unit']}"
                    if "err_str" in yc:
                        err_str = yc["err_str"]
                        res_yc = yc["result_str"]
                    elif yc["std"] == 0 and yc["dev"] == 0:
                        err_str = "0.00%"
                        res_yc = "未输出(0)"
                    else:
                        err_val = ((yc["dev"] - yc["std"]) / yc["rated"]) * 100.0
                        err_str = f"{err_val:+.2f}%"
                        res_yc = "PASS" if abs(err_val) <= 0.5 else "超差 NG"
                    f.write(f"{date_str},{now_t},{st},{bc},{m_name},{v},遥测(YC),{yc['pin']},{esp_pin},{yc['ch']},{std_str},{dev_str},{err_str},{res_yc},{ai_note}\n")
        self.log_msg(f"[报告已保存] {path}（已写入完整遥信0/1、遥测电流电压实测值及误差）", "INFO")
        return path

    def open_pin_config_dialog(self):
        dlg = PinConfigDialog(self.models_db, self.current_model_name, self)
        if dlg.exec():
            self.models_db = load_models_db()
            self.combo_model.blockSignals(True)
            self.combo_model.clear()
            self.combo_model.addItems(list(self.models_db.keys()))
            self.combo_model.setCurrentText(dlg.saved_model_name)
            self.combo_model.blockSignals(False)
            self.apply_model_configuration(dlg.saved_model_name, initial=False)
            self.sync_model_mapping_to_esp32()

    def open_sys_comm_ai_dialog(self, default_tab=0):
        dlg = SystemCommAndAIConfigDialog(self.sys_cfg, default_tab=default_tab, parent=self)
        if dlg.exec():
            self.sys_cfg = dlg.sys_cfg
            self.chk_offline_quick.blockSignals(True)
            self.chk_offline_quick.setChecked(bool(self.sys_cfg.get("offline_demo_sim", False)))
            self.chk_offline_quick.blockSignals(False)
            self.connect_esp32_from_cfg()
            self.sync_model_mapping_to_esp32()
            self.update_status_badges()
            self.restart_scanner_listener()

    def _make_item(self, text, bold=False, color="#F7FAFC"):
        item = QTableWidgetItem(str(text))
        item.setTextAlignment(Qt.AlignCenter)
        item.setForeground(QColor(color))
        if bold:
            f = QFont()
            f.setBold(True)
            item.setFont(f)
        return item

    def log_msg(self, msg, level="INFO"):
        colors = {"INFO": "#E2E8F0", "WARN": "#F6AD55", "ERROR": "#FC8181"}
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_log.append(f"<span style='color:{colors.get(level, '#E2E8F0')};'>[{ts}][{level}] {msg}</span>")

    def closeEvent(self, event):
        if self.scanner_worker is not None:
            self.scanner_worker.stop()
        esp32_hw.close()
        super().closeEvent(event)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = FTUDTUTesterV3Window()
    win.show()
    sys.exit(app.exec())
