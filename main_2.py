import sys
import math
import json
import time
import serial
import numpy as np
import os

from PyQt5.QtWidgets import *
from PyQt5.QtCore import *
from PyQt5.QtGui import *

# ======================================================
# CONFIG SERIAL
# ======================================================
try:
    esp32 = serial.Serial('COM8', 115200, timeout=1)
    time.sleep(2)
    SERIAL_OK = True
except:
    SERIAL_OK = False
    print("ESP32 NO CONECTADA - Modo Simulación")

# ======================================================
# MEDIDAS ROBOT Y OFFSETS
# ======================================================
D1 = 57.13
D2_off = 7.56
L1 = 57.06
L2 = 200.0
L3 = 188.59

OFF1 = 0
OFF2 = 0
OFF3 = 90
OFF4 = -180

# Variables Globales
subrutinas = []
modo_manual = True
electroiman_global = 0
motores_encendidos = True  # Control separado de motores
interpolacion_activa = False  # Para envío lento
ultimo_envio_esp32 = 0  # Timestamp para regular envíos (trampa anti-enloquecimiento)
MIN_DELAY_ESP32 = 0.15  # Mínimo 150ms entre envíos a ESP32

q1_global = 0
q2_global = 0
q3_global = 0
q4_global = 0

# ======================================================
# FUNCIONES MATEMÁTICAS
# ======================================================
def enviar_esp32(q1, q2, q3, electro):
    """Envía comandos al ESP32 SOLO cuando motores están ON - CON TRAMPA DE FRECUENCIA"""
    global motores_encendidos, ultimo_envio_esp32
    
    # Trampa: no enviar más de una vez cada 150ms para evitar enloquecimiento de servos
    tiempo_actual = time.time()
    if tiempo_actual - ultimo_envio_esp32 < MIN_DELAY_ESP32:
        return  # Ignorar envío si es muy pronto
    
    if SERIAL_OK and motores_encendidos:
        comando = f"{int(q1)},{int(q2)},{int(q3)},{int(electro)}\n"
        esp32.write(comando.encode())
        ultimo_envio_esp32 = tiempo_actual
        print(f"✅ Enviado a ESP32: M1={int(q1)}° M2={int(q2)}° M3={int(q3)}° E={int(electro)}")

def enviar_electroiman(electro):
    """Envía SOLO electroimán - CON TRAMPA para no saturarun SERIAL - NO afecta motores, funciona siempre"""
    global ultimo_envio_esp32
    
    # Trampa: no enviar más de una vez cada 150ms
    tiempo_actual = time.time()
    if tiempo_actual - ultimo_envio_esp32 < MIN_DELAY_ESP32:
        return  # Ignorar envío si es muy pronto
    
    if SERIAL_OK:
        # Mantener ángulos actuales pero actualizar electroimán
        comando = f"{int(q1_global)},{int(q2_global)},{int(q3_global)},{int(electro)}\n"
        esp32.write(comando.encode())
        ultimo_envio_esp32 = tiempo_actual
        print(f"✅ Electroimán enviado: {electro}")

def enviar_angulos_lento(q1_ini, q1_fin, q2_ini, q2_fin, q3_ini, q3_fin, duracion=2.0):
    """Envía ángulos de forma interpolada/lenta para proteger servos"""
    global motores_encendidos, electroiman_global, q1_global, q2_global, q3_global
    if not motores_encendidos:
        print("⚠️ MOTORES APAGADOS - No se pueden enviar ángulos")
        return
    
    pasos = max(int(duracion * 10), 10)  # 10 pasos por segundo
    for i in range(pasos + 1):
        t = i / pasos
        q1 = q1_ini + (q1_fin - q1_ini) * t
        q2 = q2_ini + (q2_fin - q2_ini) * t
        q3 = q3_ini + (q3_fin - q3_ini) * t
        
        q1_global = q1
        q2_global = q2
        q3_global = q3
        enviar_esp32(q1, q2, q3, electroiman_global)
        time.sleep(0.1)  # Envía cada 100ms

def DH(theta, d, a, alpha):
    return np.array([
        [np.cos(theta), -np.sin(theta)*np.cos(alpha), np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
        [np.sin(theta), np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
        [0, np.sin(alpha), np.cos(alpha), d],
        [0, 0, 0, 1]
    ])

def forward_kinematics(q1_ui, q2_ui, q3_ui, q4_ui):
    # Ahora con HOME en 0,0,0, aplicamos directamente los ángulos
    q1r = np.radians(q1_ui + OFF1)
    q2r = np.radians(q2_ui + OFF2) 
    q3r = np.radians(q3_ui + OFF3)
    q4r = np.radians(q4_ui + OFF4)

    A01 = DH(q1r, D1, 0, np.pi/2)
    A12 = DH(q2r, D2_off, L1, 0)
    A23 = DH(q3r, 0, L2, 0)
    A3H = DH(q4r, 0, L3, 0)

    T = A01 @ A12 @ A23 @ A3H
    return T, A01, A12, A23, A3H

def get_position(q):
    T, _, _, _, _ = forward_kinematics(q[0], q[1], q[2], q[3])
    return T[0:3, 3]

def inverse_kinematics(target):
    # Newton-Raphson iterativo
    q = np.array([0.0, 0.0, 0.0, 0.0]) # Semilla inicial HOME
    for _ in range(50):
        P = get_position(q)
        error = target - P
        if np.linalg.norm(error) < 0.1:
            break
        J = np.zeros((3,4))
        dt = 0.001
        for j in range(4):
            q_temp = q.copy()
            q_temp[j] += dt
            P2 = get_position(q_temp)
            J[:,j] = (P2 - P) / dt
        dq = np.linalg.pinv(J) @ error
        q += dq
    return q

# ======================================================
# CANVAS ROBOT (DIBUJO)
# ======================================================
class RobotWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(700, 700)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#1E1E1E"))

        cx = self.width() // 2
        cy = self.height() - 120
        scale = 0.9

        # Ángulos para visualización
        t1 = math.radians(q1_global - 90)
        t2 = math.radians(q2_global - 90)
        t3 = math.radians(q2_global + q3_global - 90)

        # Posiciones de articulaciones
        x1 = cx + L1 * math.cos(t1) * scale
        y1 = cy + L1 * math.sin(t1) * scale
        x2 = x1 + L2 * math.cos(t2) * scale
        y2 = y1 + L2 * math.sin(t2) * scale
        x3 = x2 + L3 * math.cos(t3) * scale
        y3 = y2 + L3 * math.sin(t3) * scale

        # Dibujar marco de referencia
        painter.setPen(QPen(QColor("#444"), 2, Qt.DashLine))
        painter.drawRect(40, 40, self.width()-80, self.height()-160)
        
        # Ejes XY
        painter.setPen(QPen(QColor("#FF5555"), 2))
        painter.drawLine(cx, cy, cx+80, cy)  # Eje X (rojo)
        painter.setPen(QPen(QColor("#55FF55"), 2))
        painter.drawLine(cx, cy, cx, cy-80)  # Eje Y (verde)
        
        painter.setPen(QColor("#999"))
        painter.drawText(cx+85, cy+15, "X")
        painter.drawText(cx-15, cy-85, "Y")

        # Eslabones con colores
        painter.setPen(QPen(QColor("#2C3E50"), 16, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(int(cx), int(cy), int(x1), int(y1))
        
        painter.setPen(QPen(QColor("#E74C3C"), 14, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(int(x1), int(y1), int(x2), int(y2))
        
        painter.setPen(QPen(QColor("#3498DB"), 14, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(int(x2), int(y2), int(x3), int(y3))

        # Articulaciones (puntos)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor("#2C3E50"))
        painter.drawEllipse(QPoint(int(cx), int(cy)), 20, 20)
        
        painter.setBrush(QColor("#E74C3C"))
        painter.drawEllipse(QPoint(int(x1), int(y1)), 16, 16)
        
        painter.setBrush(QColor("#3498DB"))
        painter.drawEllipse(QPoint(int(x2), int(y2)), 16, 16)
        
        painter.setBrush(QColor("#9B59B6"))  # Electroimán
        painter.drawEllipse(QPoint(int(x3), int(y3)), 18, 18)

        # Etiquetas de ángulos y posiciones
        painter.setPen(QColor("#FFF"))
        font = QFont("Consolas", 9)
        font.setBold(True)
        painter.setFont(font)
        
        painter.drawText(int(cx)-25, int(cy)+35, "BASE")
        painter.drawText(int(x1)-20, int(y1)-30, f"M1\\n{q1_global}°")
        painter.drawText(int(x2)-20, int(y2)-30, f"M2\\n{q2_global}°")
        painter.drawText(int(x3)-20, int(y3)-30, f"M3\\n{q3_global}°")
        
        # Mostrar posición del efector final
        T, _, _, _, _ = forward_kinematics(q1_global, q2_global, q3_global, q4_global)
        X, Y, Z = T[0,3], T[1,3], T[2,3]
        
        painter.setPen(QColor("#00FF00"))
        font_small = QFont("Consolas", 9)
        painter.setFont(font_small)
        painter.drawText(50, 60, f"Efector: X={X:.1f}mm Y={Y:.1f}mm Z={Z:.1f}mm")

# ======================================================
# INTERFAZ PRINCIPAL
# ======================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ROBOT 3GDL - Control SCADA")
        self.setGeometry(50, 50, 1300, 800)
        self.aplicar_estilo()
        self.initUI()
        self.cargar_subrutinas()

    def aplicar_estilo(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #00C99E; }
            QGroupBox { border: 2px solid #1A4D65; border-radius: 8px; margin-top: 10px; font-weight: bold; font-size: 14px; background-color: rgba(255,255,255,50); }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QLabel { color: #053331; font-weight: bold; }
            QPushButton { background-color: #1A4D65; color: white; border-radius: 5px; padding: 10px; font-weight: bold; }
            QPushButton:hover { background-color: #267194; }
            QPushButton:disabled { background-color: #7F8C8D; }
            QSpinBox, QDoubleSpinBox { padding: 5px; border-radius: 3px; font-size: 14px; background: white; }
            QTextEdit { background-color: #1E1E1E; color: #00FF00; font-family: Consolas; font-size: 12px; }
            QListWidget { background-color: white; border-radius: 5px; font-family: Consolas; }
        """)

    def initUI(self):
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout()

        # ======== PANEL IZQUIERDO ========
        panel_izq = QVBoxLayout()
        
        # Modos
        lay_modos = QHBoxLayout()
        self.btn_manual = QPushButton("Modo Manual")
        self.btn_subrutina = QPushButton("Modo Subrutina")
        self.btn_manual.clicked.connect(self.activar_manual)
        self.btn_subrutina.clicked.connect(self.activar_subrutina)
        lay_modos.addWidget(self.btn_manual); lay_modos.addWidget(self.btn_subrutina)
        panel_izq.addLayout(lay_modos)

        # Control Motores
        grp_motores = QGroupBox("CONTROL DE MOTORES")
        lay_m = QGridLayout()
        
        self.spins = []
        nombres = ["Base (M1)", "Hombro (M2)", "Codo (M3)"]
        default_vals = [0, 0, 0]

        for i in range(3):
            lay_m.addWidget(QLabel(nombres[i]), i, 0)
            sp = QSpinBox()
            sp.setRange(0, 180)
            sp.setValue(default_vals[i])
            sp.valueChanged.connect(self.actualizar_robot)
            lay_m.addWidget(sp, i, 1)
            self.spins.append(sp)

        # Botón para encender/apagar motores
        self.btn_motores = QPushButton("MOTORES: ON")
        self.btn_motores.setStyleSheet("background-color: #27AE60;")
        self.btn_motores.clicked.connect(self.toggle_motores)
        lay_m.addWidget(self.btn_motores, 3, 0, 1, 2)
        
        self.btn_electro = QPushButton("Electroimán: OFF")
        self.btn_electro.setStyleSheet("background-color: #C0392B;")
        self.btn_electro.clicked.connect(self.toggle_electro)
        lay_m.addWidget(self.btn_electro, 4, 0, 1, 2)
        
        self.btn_home = QPushButton("IR A HOME (0, 0, 0)")
        self.btn_home.setStyleSheet("background-color: #D35400;")
        self.btn_home.clicked.connect(self.go_home)
        lay_m.addWidget(self.btn_home, 5, 0, 1, 2)
        
        self.btn_matriz = QPushButton("📊 Calcular Matriz")
        self.btn_matriz.setStyleSheet("background-color: #8E44AD;")
        self.btn_matriz.clicked.connect(self.calcular_matriz_manual)
        lay_m.addWidget(self.btn_matriz, 6, 0, 1, 2)
        
        grp_motores.setLayout(lay_m)
        panel_izq.addWidget(grp_motores)

        # Cinemática Inversa
        grp_ik = QGroupBox("CINEMÁTICA INVERSA")
        lay_ik = QGridLayout()
        self.targetX = QDoubleSpinBox(); self.targetX.setRange(-1000, 1000)
        self.targetY = QDoubleSpinBox(); self.targetY.setRange(-1000, 1000)
        self.targetZ = QDoubleSpinBox(); self.targetZ.setRange(-1000, 1000)
        lay_ik.addWidget(QLabel("X:"), 0, 0); lay_ik.addWidget(self.targetX, 0, 1)
        lay_ik.addWidget(QLabel("Y:"), 1, 0); lay_ik.addWidget(self.targetY, 1, 1)
        lay_ik.addWidget(QLabel("Z:"), 2, 0); lay_ik.addWidget(self.targetZ, 2, 1)
        btn_ik = QPushButton("Resolver y Mover"); btn_ik.clicked.connect(self.resolver_inversa)
        lay_ik.addWidget(btn_ik, 3, 0, 1, 2)
        grp_ik.setLayout(lay_ik)
        panel_izq.addWidget(grp_ik)

        # Subrutinas
        self.grp_sub = QGroupBox("SUBRUTINAS - PUNTO A PUNTO")
        lay_sub = QVBoxLayout()
        
        # Campos de entrada para ángulos objetivos
        lay_objetivos = QGridLayout()
        self.obj_q1 = QSpinBox(); self.obj_q1.setRange(0, 180); self.obj_q1.setValue(0)
        self.obj_q2 = QSpinBox(); self.obj_q2.setRange(0, 180); self.obj_q2.setValue(0)
        self.obj_q3 = QSpinBox(); self.obj_q3.setRange(0, 180); self.obj_q3.setValue(0)
        self.obj_electro = QCheckBox("Electroimán ON")
        
        lay_objetivos.addWidget(QLabel("M1 Objetivo:"), 0, 0); lay_objetivos.addWidget(self.obj_q1, 0, 1)
        lay_objetivos.addWidget(QLabel("M2 Objetivo:"), 1, 0); lay_objetivos.addWidget(self.obj_q2, 1, 1)
        lay_objetivos.addWidget(QLabel("M3 Objetivo:"), 2, 0); lay_objetivos.addWidget(self.obj_q3, 2, 1)
        lay_objetivos.addWidget(self.obj_electro, 3, 0, 1, 2)
        
        lay_sub.addLayout(lay_objetivos)
        
        # Opciones de tiempo
        lay_tiempo = QHBoxLayout()
        self.tiempo = QDoubleSpinBox(); self.tiempo.setRange(0.1, 10); self.tiempo.setValue(2.0)
        lay_tiempo.addWidget(QLabel("Duración (seg):"))
        lay_tiempo.addWidget(self.tiempo)
        lay_sub.addLayout(lay_tiempo)
        
        # Botones de control de puntos
        lay_botones_puntos = QHBoxLayout()
        btn_guardar = QPushButton("💾 Guardar Punto"); btn_guardar.clicked.connect(self.guardar_punto)
        btn_ir = QPushButton("▶ IR A PUNTO"); btn_ir.clicked.connect(self.ir_a_punto)
        lay_botones_puntos.addWidget(btn_guardar); lay_botones_puntos.addWidget(btn_ir)
        lay_sub.addLayout(lay_botones_puntos)
        
        # Lista de puntos guardados
        self.lista = QListWidget()
        lay_sub.addWidget(QLabel("Puntos guardados:"))
        lay_sub.addWidget(self.lista)
        
        # Botones para ejecutar
        lay_botones_ejecucion = QHBoxLayout()
        btn_run = QPushButton("▶ EJECUTAR SUBRUTINA")
        btn_run.setStyleSheet("background-color: #27AE60; font-weight: bold;")
        btn_run.clicked.connect(self.ejecutar_subrutina)
        btn_matrices = QPushButton("📊 Ver Matrices")
        btn_matrices.clicked.connect(self.ver_matrices_puntos)
        lay_botones_ejecucion.addWidget(btn_run); lay_botones_ejecucion.addWidget(btn_matrices)
        lay_sub.addLayout(lay_botones_ejecucion)
        
        # Botones para gestionar
        lay_botones_gestionar = QHBoxLayout()
        btn_limpiar = QPushButton("🗑️ Limpiar Puntos")
        btn_limpiar.setStyleSheet("background-color: #E74C3C;")
        btn_limpiar.clicked.connect(self.limpiar_puntos)
        btn_editar = QPushButton("✏️ Editar Puntos")
        btn_editar.clicked.connect(self.editar_puntos)
        lay_botones_gestionar.addWidget(btn_limpiar); lay_botones_gestionar.addWidget(btn_editar)
        lay_sub.addLayout(lay_botones_gestionar)
        
        self.grp_sub.setLayout(lay_sub)
        panel_izq.addWidget(self.grp_sub)

        # ======== PANEL DERECHO ========
        panel_der = QVBoxLayout()
        self.robot_widget = RobotWidget()
        panel_der.addWidget(self.robot_widget)

        self.info = QTextEdit()
        self.info.setReadOnly(True)
        panel_der.addWidget(self.info)

        main_layout.addLayout(panel_izq, 1)
        main_layout.addLayout(panel_der, 2)
        central.setLayout(main_layout)

        self.activar_manual()
        self.actualizar_robot()

    # ==================================================
    # LÓGICA DE LA INTERFAZ
    # ==================================================
    def activar_manual(self):
        self.btn_manual.setEnabled(False)
        self.btn_subrutina.setEnabled(True)
        self.grp_sub.setEnabled(False)

    def activar_subrutina(self):
        self.btn_manual.setEnabled(True)
        self.btn_subrutina.setEnabled(False)
        self.grp_sub.setEnabled(True)
    
    def toggle_motores(self):
        """Enciende/apaga los motores"""
        global motores_encendidos
        motores_encendidos = not motores_encendidos
        if motores_encendidos:
            self.btn_motores.setText("MOTORES: ON")
            self.btn_motores.setStyleSheet("background-color: #27AE60;")
            # Al encender, enviar posición actual
            enviar_esp32(q1_global, q2_global, q3_global, electroiman_global)
        else:
            self.btn_motores.setText("MOTORES: OFF")
            self.btn_motores.setStyleSheet("background-color: #C0392B;")
            # Al apagar, no enviar nada

    def toggle_electro(self):
        global electroiman_global
        electroiman_global = not electroiman_global
        if electroiman_global:
            self.btn_electro.setText("Electroimán: ON")
            self.btn_electro.setStyleSheet("background-color: #27AE60;")
            print("🧲 Electroimán ACTIVADO")
        else:
            self.btn_electro.setText("Electroimán: OFF")
            self.btn_electro.setStyleSheet("background-color: #C0392B;")
            print("🧲 Electroimán DESACTIVADO")
        # Enviar electroimán SIEMPRE, independientemente del estado de motores
        enviar_electroiman(electroiman_global)
        self.robot_widget.update()

    def go_home(self):
        """Va a posición HOME (0, 0, 0) de forma lenta (2 segundos)"""
        enviar_angulos_lento(q1_global, 0, q2_global, 0, q3_global, 0, duracion=2.0)
        self.spins[0].setValue(0)
        self.spins[1].setValue(0)
        self.spins[2].setValue(0)

    def actualizar_robot(self):
        global q1_global, q2_global, q3_global, q4_global, motores_encendidos
        q1_global = self.spins[0].value()
        q2_global = self.spins[1].value()
        q3_global = self.spins[2].value()
        q4_global = 0  # M4 eliminado - siempre 0
        
        self.robot_widget.update()
        self.actualizar_info()
        # NO enviamos a ESP32 aquí - solo visualizamos

    def enviar_actual(self):
        enviar_esp32(q1_global, q2_global, q3_global, electroiman_global)
    
    def ir_a_punto(self):
        """Va a los ángulos objetivos de forma lenta"""
        q1_obj = self.obj_q1.value()
        q2_obj = self.obj_q2.value()
        q3_obj = self.obj_q3.value()
        duracion = self.tiempo.value()
        
        enviar_angulos_lento(q1_global, q1_obj, q2_global, q2_obj, q3_global, q3_obj, duracion=duracion)
        self.spins[0].setValue(q1_obj)
        self.spins[1].setValue(q2_obj)
        self.spins[2].setValue(q3_obj)

    def guardar_punto(self):
        """Guarda el punto objetivo actual en la subrutina"""
        punto = {
            "q1": self.obj_q1.value(),
            "q2": self.obj_q2.value(),
            "q3": self.obj_q3.value(),
            "q4": 0,
            "electro": int(self.obj_electro.isChecked()),
            "duracion": self.tiempo.value()
        }
        subrutinas.append(punto)
        self.lista.addItem(f"P{len(subrutinas)}: M1={punto['q1']}° M2={punto['q2']}° M3={punto['q3']}° E={punto['electro']} [{punto['duracion']:.1f}s]")
        with open("subrutinas.json", "w") as archivo:
            json.dump(subrutinas, archivo, indent=4)
        QMessageBox.information(self, "✅ Guardado", f"Punto {len(subrutinas)} guardado exitosamente")

    def cargar_subrutinas(self):
        global subrutinas
        if os.path.exists("subrutinas.json"):
            with open("subrutinas.json", "r") as archivo:
                subrutinas = json.load(archivo)
                for idx, p in enumerate(subrutinas, 1):
                    duracion = p.get('duracion', 1.5)
                    self.lista.addItem(f"P{idx}: M1={p['q1']}° M2={p['q2']}° M3={p['q3']}° E={p['electro']} [{duracion:.1f}s]")

    def ejecutar_subrutina(self):
        """Ejecuta la subrutina guardada con envío lento de ángulos"""
        if not subrutinas:
            QMessageBox.warning(self, "⚠️ Vacío", "No hay puntos en la subrutina")
            return
        
        global electroiman_global, q1_global, q2_global, q3_global
        self.setEnabled(False)
        
        try:
            for idx, punto in enumerate(subrutinas):
                duracion = punto.get('duracion', 2.0)
                q1_dest = punto["q1"]
                q2_dest = punto["q2"]
                q3_dest = punto["q3"]
                electroiman_global = punto["electro"]
                
                # Envío lento de ángulos
                enviar_angulos_lento(q1_global, q1_dest, q2_global, q2_dest, q3_global, q3_dest, duracion=duracion)
                
                # Actualizar interfaz
                self.spins[0].setValue(int(q1_dest))
                self.spins[1].setValue(int(q2_dest))
                self.spins[2].setValue(int(q3_dest))
                
                QApplication.processEvents()
        except Exception as e:
            QMessageBox.critical(self, "❌ Error", f"Error ejecutando subrutina: {str(e)}")
        finally:
            self.setEnabled(True)
    
    def ver_matrices_puntos(self):
        """Muestra las matrices cinemáticas de todos los puntos"""
        if not subrutinas:
            QMessageBox.warning(self, "⚠️ Vacío", "No hay puntos para mostrar")
            return
        
        dialog = QDialog(self)
        dialog.setWindowTitle("Matrices Cinemáticas de Puntos")
        dialog.setGeometry(100, 100, 1000, 600)
        layout = QVBoxLayout(dialog)
        
        text_edit = QTextEdit()
        text_edit.setReadOnly(True)
        
        matrices_text = ""
        for idx, punto in enumerate(subrutinas, 1):
            T, _, _, _, _ = forward_kinematics(punto["q1"], punto["q2"], punto["q3"], 0)
            X, Y, Z = T[0,3], T[1,3], T[2,3]
            matrices_text += f"\n{'='*50}\nPUNTO {idx}\n{'='*50}\n"
            matrices_text += f"Ángulos: M1={punto['q1']}° M2={punto['q2']}° M3={punto['q3']}°\n"
            matrices_text += f"Posición: X={X:.2f}mm Y={Y:.2f}mm Z={Z:.2f}mm\n"
            matrices_text += f"Matriz T:\n{np.round(T, 3)}\n"
        
        text_edit.setText(matrices_text)
        layout.addWidget(text_edit)
        
        dialog.exec_()
    
    def limpiar_puntos(self):
        """Limpia todos los puntos de la subrutina"""
        global subrutinas
        reply = QMessageBox.question(self, "⚠️ Confirmación", "¿Limpiar todos los puntos?", QMessageBox.Yes | QMessageBox.No)
        if reply == QMessageBox.Yes:
            subrutinas = []
            self.lista.clear()
            if os.path.exists("subrutinas.json"):
                os.remove("subrutinas.json")
            QMessageBox.information(self, "✅ Limpiado", "Todos los puntos han sido eliminados")
    
    def editar_puntos(self):
        """Abre un diálogo para editar los puntos guardados"""
        if not subrutinas:
            QMessageBox.warning(self, "⚠️ Vacío", "No hay puntos para editar")
            return
        
        dialog = QDialog(self)
        dialog.setWindowTitle("Editar Puntos")
        dialog.setGeometry(100, 100, 600, 400)
        layout = QVBoxLayout(dialog)
        
        # Lista de puntos con botones de eliminar
        for idx, punto in enumerate(subrutinas):
            item_layout = QHBoxLayout()
            label = QLabel(f"P{idx+1}: M1={punto['q1']}° M2={punto['q2']}° M3={punto['q3']}°")
            btn_eliminar = QPushButton("Eliminar")
            btn_eliminar.clicked.connect(lambda checked, i=idx: self.eliminar_punto(i))
            item_layout.addWidget(label)
            item_layout.addWidget(btn_eliminar)
            layout.addLayout(item_layout)
        
        btn_cerrar = QPushButton("Cerrar")
        btn_cerrar.clicked.connect(dialog.close)
        layout.addWidget(btn_cerrar)
        
        dialog.exec_()
    
    def eliminar_punto(self, indice):
        """Elimina un punto específico de la subrutina"""
        global subrutinas
        if 0 <= indice < len(subrutinas):
            subrutinas.pop(indice)
            self.lista.clear()
            for idx, p in enumerate(subrutinas, 1):
                duracion = p.get('duracion', 1.5)
                self.lista.addItem(f"P{idx}: M1={p['q1']}° M2={p['q2']}° M3={p['q3']}° E={p['electro']} [{duracion:.1f}s]")
            with open("subrutinas.json", "w") as archivo:
                json.dump(subrutinas, archivo, indent=4)
            QMessageBox.information(self, "✅ Eliminado", f"Punto {indice+1} eliminado")
    
    def calcular_matriz_manual(self):
        """Calcula y muestra la matriz cinemática para la posición manual actual"""
        T, A01, A12, A23, A3H = forward_kinematics(q1_global, q2_global, q3_global, q4_global)
        X, Y, Z = T[0,3], T[1,3], T[2,3]
        
        dialog = QDialog(self)
        dialog.setWindowTitle("Matriz Cinemática - Punto Manual")
        dialog.setGeometry(100, 100, 900, 700)
        layout = QVBoxLayout(dialog)
        
        text_edit = QTextEdit()
        text_edit.setReadOnly(True)
        text_edit.setFont(QFont("Consolas", 9))
        
        matrices_text = f"""
{'='*80}
ANÁLISIS CINEMÁTICO - POSICIÓN MANUAL ACTUAL
{'='*80}

ÁNGULOS CONFIGURADOS (grados):
  M1 (Base):     {q1_global}°
  M2 (Hombro):   {q2_global}°
  M3 (Codo):     {q3_global}°
  M4 (Efector):  {q4_global}°

POSICIÓN DEL EFECTOR FINAL (mm):
  X = {X:.2f} mm
  Y = {Y:.2f} mm
  Z = {Z:.2f} mm

{'='*80}
MATRICES DE TRANSFORMACIÓN DH
{'='*80}

Matriz A01 (Base a Hombro):
{np.round(A01, 4)}

Matriz A12 (Hombro a Codo):
{np.round(A12, 4)}

Matriz A23 (Codo a Efector Inicio):
{np.round(A23, 4)}

Matriz A3H (Efector):
{np.round(A3H, 4)}

{'='*80}
MATRIZ RESULTANTE T (Transformación Total 0→Efector)
{'='*80}

T = A01 × A12 × A23 × A3H:

{np.round(T, 4)}

Orientación (Matriz de Rotación 3×3):
{np.round(T[:3,:3], 4)}

Posición (Vector):
{np.round(T[:3,3], 4)}

{'='*80}
INFORMACIÓN ADICIONAL
{'='*80}

Alcance aproximado:
  Distancia máxima: {L1 + L2 + L3:.2f} mm
  
Offsets DH:
  OFF1 = {OFF1}°
  OFF2 = {OFF2}°
  OFF3 = {OFF3}°
  OFF4 = {OFF4}°

Parámetros del Robot:
  D1 = {D1} mm
  D2_off = {D2_off} mm
  L1 = {L1} mm
  L2 = {L2} mm
  L3 = {L3} mm
"""
        
        text_edit.setText(matrices_text)
        layout.addWidget(text_edit)
        
        # Botón para copiar al portapapeles
        btn_copiar = QPushButton("📋 Copiar Texto")
        btn_copiar.clicked.connect(lambda: QApplication.clipboard().setText(matrices_text))
        layout.addWidget(btn_copiar)
        
        dialog.exec_()
    
    def resolver_inversa(self):
        """Resuelve cinemática inversa y mueve el robot"""
        target = np.array([self.targetX.value(), self.targetY.value(), self.targetZ.value()])
        q = inverse_kinematics(target)
        for i in range(3):
            # Restringir ángulos físicos
            val = int(np.clip(q[i], 0, 180))
            self.spins[i].setValue(val)

    def actualizar_info(self):
        T, A01, A12, A23, A3H = forward_kinematics(q1_global, q2_global, q3_global, q4_global)
        X, Y, Z = T[0,3], T[1,3], T[2,3]
        
        texto = f"""=== POSICIÓN FINAL DEL EFECTOR ===
X = {X:.2f} mm
Y = {Y:.2f} mm
Z = {Z:.2f} mm

=== ÁNGULOS FÍSICOS ===
Q1: {q1_global}° | Q2: {q2_global}° | Q3: {q3_global}° | Q4: {q4_global}°

=== MATRIZ CINEMÁTICA DIRECTA (T) ===
{np.round(T, 2)}
"""
        self.info.setText(texto)

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())