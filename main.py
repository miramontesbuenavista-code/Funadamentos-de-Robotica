import sys
import math
import json
import time
import serial
import numpy as np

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
    print("ESP32 NO CONECTADA")


# ======================================================
# MEDIDAS ROBOT
# ======================================================

D1 = 57.13
D2_off = 7.56
L1 = 57.06
L2 = 200.0
L3 = 188.59

# Offsets
OFF1 = 0
OFF2 = 0
OFF3 = 90
OFF4 = -180


# ======================================================
# VARIABLES GLOBALES
# ======================================================

subrutinas = []

modo_manual = True
modo_subrutina = False

q1_global = 0
q2_global = 0
q3_global = 0
q4_global = 0

electroiman_global = 0


# ======================================================
# FUNCIONES SERIAL
# ======================================================

def enviar_esp32(q1, q2, q3, electro):

    if SERIAL_OK:

        comando = f"{int(q1)},{int(q2)},{int(q3)},{int(electro)}\n"

        esp32.write(comando.encode())

        print("Enviado:", comando)


# ======================================================
# MATRIZ DH
# ======================================================

def DH(theta, d, a, alpha):

    return np.array([

        [np.cos(theta), -np.sin(theta)*np.cos(alpha),
         np.sin(theta)*np.sin(alpha), a*np.cos(theta)],

        [np.sin(theta), np.cos(theta)*np.cos(alpha),
         -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],

        [0, np.sin(alpha), np.cos(alpha), d],

        [0,0,0,1]
    ])


# ======================================================
# CINEMATICA DIRECTA
# ======================================================

def forward_kinematics(q1, q2, q3, q4):

    q1r = np.radians(q1 + OFF1)
    q2r = np.radians(q2 + OFF2)
    q3r = np.radians(q3 + OFF3)
    q4r = np.radians(q4 + OFF4)

    A01 = DH(q1r, D1, 0, np.pi/2)
    A12 = DH(q2r, D2_off, L1, 0)
    A23 = DH(q3r, 0, L2, 0)
    A3H = DH(q4r, 0, L3, 0)

    T = A01 @ A12 @ A23 @ A3H

    return T, A01, A12, A23, A3H


# ======================================================
# OBTENER POSICION
# ======================================================

def get_position(q):

    T, _, _, _, _ = forward_kinematics(
        q[0], q[1], q[2], q[3]
    )

    return T[0:3, 3]


# ======================================================
# CINEMATICA INVERSA
# ======================================================

def inverse_kinematics(target):

    q = np.array([10.0, 10.0, 10.0, 10.0])

    for i in range(50):

        P = get_position(q)

        error = target - P

        if np.linalg.norm(error) < 0.01:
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
# DIBUJO ROBOT
# ======================================================

class RobotWidget(QWidget):

    def __init__(self):
        super().__init__()
        self.setMinimumSize(600,600)

    def paintEvent(self, event):

        global q1_global
        global q2_global
        global q3_global

        painter = QPainter(self)

        painter.setRenderHint(QPainter.Antialiasing)

        cx = 300
        cy = 500

        scale = 1

        t1 = math.radians(q1_global)
        t2 = math.radians(q2_global)
        t3 = math.radians(q3_global)

        x1 = cx + L1 * math.cos(t1) * scale
        y1 = cy - L1 * math.sin(t1) * scale

        x2 = x1 + L2 * math.cos(t1+t2) * scale
        y2 = y1 - L2 * math.sin(t1+t2) * scale

        x3 = x2 + L3 * math.cos(t1+t2+t3) * scale
        y3 = y2 - L3 * math.sin(t1+t2+t3) * scale

        # Base
        painter.setPen(QPen(Qt.black, 15))
        painter.drawPoint(cx, cy)

        # Link 1
        painter.setPen(QPen(Qt.red, 8))
        painter.drawLine(cx, cy, int(x1), int(y1))

        # Joint 1
        painter.setPen(QPen(Qt.red, 18))
        painter.drawPoint(int(x1), int(y1))

        # Link 2
        painter.setPen(QPen(Qt.green, 8))
        painter.drawLine(int(x1), int(y1), int(x2), int(y2))

        # Joint 2
        painter.setPen(QPen(Qt.green, 18))
        painter.drawPoint(int(x2), int(y2))

        # Link 3
        painter.setPen(QPen(Qt.blue, 8))
        painter.drawLine(int(x2), int(y2), int(x3), int(y3))

        # End effector
        painter.setPen(QPen(Qt.magenta, 20))
        painter.drawPoint(int(x3), int(y3))

        painter.setPen(QPen(Qt.black, 3))
        painter.drawText(int(x1)+10, int(y1), "Motor 1")
        painter.drawText(int(x2)+10, int(y2), "Motor 2")
        painter.drawText(int(x3)+10, int(y3), "Electroiman")


# ======================================================
# VENTANA PRINCIPAL
# ======================================================

class MainWindow(QMainWindow):

    def __init__(self):

        super().__init__()

        self.setWindowTitle("Robot 3GDL")

        self.setGeometry(50,50,1400,800)

        self.initUI()


    def initUI(self):

        central = QWidget()

        self.setCentralWidget(central)

        main_layout = QHBoxLayout()

        # ==================================================
        # PANEL IZQUIERDO
        # ==================================================

        panel = QVBoxLayout()

        # TITULO
        titulo = QLabel("CONTROL ROBOT 3GDL")
        titulo.setFont(QFont("Arial", 18))
        panel.addWidget(titulo)

        # MODOS
        self.btn_manual = QPushButton("Manual")
        self.btn_subrutina = QPushButton("Subrutina")

        self.btn_manual.clicked.connect(self.activar_manual)
        self.btn_subrutina.clicked.connect(self.activar_subrutina)

        panel.addWidget(self.btn_manual)
        panel.addWidget(self.btn_subrutina)

        # ==================================================
        # MOTORES
        # ==================================================

        # MOTOR 1
        panel.addWidget(QLabel("Angulo Motor 1"))

        self.motor1 = QSpinBox()
        self.motor1.setRange(0,180)
        self.motor1.valueChanged.connect(self.actualizar_robot)

        panel.addWidget(self.motor1)

        # MOTOR 2
        panel.addWidget(QLabel("Angulo Motor 2"))

        self.motor2 = QSpinBox()
        self.motor2.setRange(0,180)
        self.motor2.valueChanged.connect(self.actualizar_robot)

        panel.addWidget(self.motor2)

        # MOTOR 3
        panel.addWidget(QLabel("Angulo Motor 3"))

        self.motor3 = QSpinBox()
        self.motor3.setRange(0,180)
        self.motor3.valueChanged.connect(self.actualizar_robot)

        panel.addWidget(self.motor3)

        # MOTOR 4
        panel.addWidget(QLabel("Angulo Motor 4"))

        self.motor4 = QSpinBox()
        self.motor4.setRange(0,180)
        self.motor4.valueChanged.connect(self.actualizar_robot)

        panel.addWidget(self.motor4)

        # ELECTROIMAN
        self.btn_electro = QPushButton("Electroiman OFF")
        self.btn_electro.clicked.connect(self.toggle_electro)

        panel.addWidget(self.btn_electro)

        # ==================================================
        # HOME
        # ==================================================

        self.btn_home = QPushButton("HOME")
        self.btn_home.clicked.connect(self.go_home)

        panel.addWidget(self.btn_home)

        # ==================================================
        # SUBRUTINAS
        # ==================================================

        self.btn_guardar = QPushButton("Guardar Punto")
        self.btn_guardar.clicked.connect(self.guardar_punto)

        panel.addWidget(self.btn_guardar)

        panel.addWidget(QLabel("Tiempo entre puntos (seg)"))

        self.tiempo = QDoubleSpinBox()
        self.tiempo.setValue(1)
        self.tiempo.setRange(0.1,20)

        panel.addWidget(self.tiempo)

        self.btn_run = QPushButton("Ejecutar Subrutina")
        self.btn_run.clicked.connect(self.ejecutar_subrutina)

        panel.addWidget(self.btn_run)

        # LISTA
        self.lista = QListWidget()

        panel.addWidget(self.lista)

        # ==================================================
        # CINEMATICA INVERSA
        # ==================================================

        panel.addWidget(QLabel("Objetivo X"))
        self.targetX = QDoubleSpinBox()
        self.targetX.setRange(-1000,1000)
        panel.addWidget(self.targetX)

        panel.addWidget(QLabel("Objetivo Y"))
        self.targetY = QDoubleSpinBox()
        self.targetY.setRange(-1000,1000)
        panel.addWidget(self.targetY)

        panel.addWidget(QLabel("Objetivo Z"))
        self.targetZ = QDoubleSpinBox()
        self.targetZ.setRange(-1000,1000)
        panel.addWidget(self.targetZ)

        self.btn_inverse = QPushButton("Resolver Inversa")
        self.btn_inverse.clicked.connect(self.resolver_inversa)

        panel.addWidget(self.btn_inverse)

        # ==================================================
        # PANEL DERECHO
        # ==================================================

        right_layout = QVBoxLayout()

        self.robot_widget = RobotWidget()

        right_layout.addWidget(self.robot_widget)

        self.info = QTextEdit()
        self.info.setReadOnly(True)

        right_layout.addWidget(self.info)

        main_layout.addLayout(panel, 1)
        main_layout.addLayout(right_layout, 2)

        central.setLayout(main_layout)

        self.actualizar_info()


    # ==================================================
    # MODOS
    # ==================================================

    def activar_manual(self):

        global modo_manual
        global modo_subrutina

        modo_manual = True
        modo_subrutina = False

        self.btn_manual.setEnabled(False)
        self.btn_subrutina.setEnabled(True)


    def activar_subrutina(self):

        global modo_manual
        global modo_subrutina

        modo_manual = False
        modo_subrutina = True

        self.btn_subrutina.setEnabled(False)
        self.btn_manual.setEnabled(True)


    # ==================================================
    # ELECTROIMAN
    # ==================================================

    def toggle_electro(self):

        global electroiman_global

        electroiman_global = not electroiman_global

        if electroiman_global:
            self.btn_electro.setText("Electroiman ON")
        else:
            self.btn_electro.setText("Electroiman OFF")

        self.enviar_actual()


    # ==================================================
    # HOME
    # ==================================================

    def go_home(self):

        self.motor1.setValue(0)
        self.motor2.setValue(0)
        self.motor3.setValue(0)
        self.motor4.setValue(0)

        self.actualizar_robot()


    # ==================================================
    # ACTUALIZAR ROBOT
    # ==================================================

    def actualizar_robot(self):

        global q1_global
        global q2_global
        global q3_global
        global q4_global

        q1_global = self.motor1.value()
        q2_global = self.motor2.value()
        q3_global = self.motor3.value()
        q4_global = self.motor4.value()

        self.robot_widget.update()

        self.actualizar_info()

        self.enviar_actual()


    # ==================================================
    # ENVIAR ACTUAL
    # ==================================================

    def enviar_actual(self):

        enviar_esp32(
            self.motor1.value(),
            self.motor2.value(),
            self.motor3.value(),
            electroiman_global
        )


    # ==================================================
    # GUARDAR PUNTO
    # ==================================================

    def guardar_punto(self):

        punto = {
            "q1": self.motor1.value(),
            "q2": self.motor2.value(),
            "q3": self.motor3.value(),
            "q4": self.motor4.value(),
            "electro": electroiman_global
        }

        subrutinas.append(punto)

        self.lista.addItem(str(punto))

        with open("subrutinas.json", "w") as archivo:
            json.dump(subrutinas, archivo, indent=4)


    # ==================================================
    # EJECUTAR SUBRUTINA
    # ==================================================

    def ejecutar_subrutina(self):

        delay = self.tiempo.value()

        for punto in subrutinas:

            self.motor1.setValue(punto["q1"])
            self.motor2.setValue(punto["q2"])
            self.motor3.setValue(punto["q3"])
            self.motor4.setValue(punto["q4"])

            global electroiman_global

            electroiman_global = punto["electro"]

            if electroiman_global:
                self.btn_electro.setText("Electroiman ON")
            else:
                self.btn_electro.setText("Electroiman OFF")

            self.enviar_actual()

            QApplication.processEvents()

            time.sleep(delay)


    # ==================================================
    # RESOLVER INVERSA
    # ==================================================

    def resolver_inversa(self):

        x = self.targetX.value()
        y = self.targetY.value()
        z = self.targetZ.value()

        target = np.array([x,y,z])

        q = inverse_kinematics(target)

        self.motor1.setValue(int(q[0]))
        self.motor2.setValue(int(q[1]))
        self.motor3.setValue(int(q[2]))
        self.motor4.setValue(int(q[3]))


    # ==================================================
    # INFO
    # ==================================================

    def actualizar_info(self):

        T, A01, A12, A23, A3H = forward_kinematics(
            q1_global,
            q2_global,
            q3_global,
            q4_global
        )

        X = T[0,3]
        Y = T[1,3]
        Z = T[2,3]

        texto = f"""
==============================
MATRIZ A01
==============================

{A01}

==============================
MATRIZ A12
==============================

{A12}

==============================
MATRIZ A23
==============================

{A23}

==============================
MATRIZ A3H
==============================

{A3H}

==============================
CINEMATICA DIRECTA
==============================

{T}

POSICION FINAL:

X = {X:.2f}
Y = {Y:.2f}
Z = {Z:.2f}

==============================
ANGULOS ACTUALES
==============================

Q1 = {q1_global}
Q2 = {q2_global}
Q3 = {q3_global}
Q4 = {q4_global}
"""

        self.info.setText(texto)


# ======================================================
# MAIN
# ======================================================

app = QApplication(sys.argv)

window = MainWindow()
window.show()

sys.exit(app.exec_())
