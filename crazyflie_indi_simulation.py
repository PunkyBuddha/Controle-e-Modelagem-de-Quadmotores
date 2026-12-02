#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Simulação de controle de posição do Crazyflie (controle linear + IBKS/INDI).

Tradução para Python do script MATLAB ``Crazyflie_INDI_simulation.m``.
A lógica do laço de controle/simulação foi mantida idêntica à original:
  - Planejador de movimento (lemniscata / pringles / posicionamento)
  - Lei de controle linear e lei de controle incremental (IBKS)
  - Controle em z (velocidade) e em psi (orientação)
  - Integração de Euler com passo T_run
  - Animação 3D (opcional) e gráficos de erro, posição, velocidade,
    aceleração e esforço de controle ao final.

Uso:
    python3 crazyflie_indi_simulation.py              # com animação
    python3 crazyflie_indi_simulation.py --sem-animacao
    python3 crazyflie_indi_simulation.py --trajetoria pringles

Dependências: numpy, matplotlib
"""

import argparse
import os
import sys
import time
import rospy
from std_srvs.srv import SetBool
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

rospy.init_node("controle_CF", disable_signals=True)

def usar_venv_do_projeto():
    """Se o script for executado com outro interpretador (ex.: /bin/python3),
    reexecuta-o automaticamente com o Python do .venv do projeto."""
    venv = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".venv")
    venv_py = os.path.join(venv, "bin", "python")
    if (os.path.exists(venv_py)
            and os.path.realpath(sys.prefix) != os.path.realpath(venv)
            and not os.environ.get("CRAZYFLIE_SEM_REEXEC")):
        os.environ["CRAZYFLIE_SEM_REEXEC"] = "1"  # evita laço infinito
        os.execv(venv_py, [venv_py] + sys.argv)


if __name__ == "__main__":
    usar_venv_do_projeto()

try:
    import numpy as np
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401  (registra projeção 3d)
    import numpy as np
    from scipy.linalg import expm
    import pygame
except Exception as erro:  # numpy/matplotlib ausentes ou incompatíveis
    sys.exit(
        f"Erro ao importar numpy/matplotlib: {erro}\n\n"
        "Provável incompatibilidade entre o matplotlib do sistema e o numpy 2.\n"
        "Execute usando o ambiente virtual do projeto:\n"
        "    .venv/bin/python crazyflie_indi_simulation.py\n"
        "ou crie-o com:\n"
        "    python3 -m venv .venv && .venv/bin/pip install -r requirements.txt"
    )


def sat(x, lim=1.0):
    """Saturação simétrica: min(max(x, -lim), lim)."""
    return min(max(x, -lim), lim)


def rotacao_zyx(psi, theta, phi):
    """Matriz de rotação 3D (Z-Y-X) do referencial do corpo para o inercial."""
    cz, sz = np.cos(psi), np.sin(psi)
    cy, sy = np.cos(theta), np.sin(theta)
    cx, sx = np.cos(phi), np.sin(phi)
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    return Rz @ Ry @ Rx


def desenhar_quadrimotor(ax, X, psi, theta, phi, l=0.22):
    """Desenha os 4 braços em configuração X, rotores e eixos do corpo."""
    R3 = rotacao_zyx(psi, theta, phi)
    # Pontas dos braços em X no referencial do corpo:
    # M1 frente-dir (-45°), M4 frente-esq (+45°), M2 trás-dir (-135°), M3 trás-esq (+135°)
    ang = np.deg2rad([45.0, -45.0, 135.0, -135.0])
    pontas = [X + R3 @ np.array([l * np.cos(a), l * np.sin(a), 0.0]) for a in ang]

    # Dois braços cruzando no centro (frente-esq <-> trás-dir, frente-dir <-> trás-esq)
    for i, j in [(0, 3), (1, 2)]:
        ax.plot([pontas[i][0], pontas[j][0]],
                [pontas[i][1], pontas[j][1]],
                [pontas[i][2], pontas[j][2]], "k-", lw=2)

    # Rotores: vermelhos na frente, azuis atrás
    for i, cor in [(0, "r"), (1, "r"), (2, "b"), (3, "b")]:
        ax.plot([pontas[i][0]], [pontas[i][1]], [pontas[i][2]],
                marker="o", color=cor, markersize=5)

    # Eixo frontal (+x_b) e eixo de empuxo (+z_b) para evidenciar atitude
    frente = X + R3 @ np.array([l * 1.15, 0.0, 0.0])
    empuxo = X + R3 @ np.array([0.0, 0.0, l * 0.9])
    ax.plot([X[0], frente[0]], [X[1], frente[1]], [X[2], frente[2]], "r-", lw=1.5)
    ax.plot([X[0], empuxo[0]], [X[1], empuxo[1]], [X[2], empuxo[2]], "m-", lw=1.5)


# =============================================================================
# PLANEJADOR DE MOVIMENTO
# =============================================================================
def takeoff(t, X_inicial):
    if t < 5:
        Xd = np.array([X_inicial[0], X_inicial[1], 0.7])
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)
        psid = np.zeros(2)
        t_end_takeoff = t
    else:
        Xd = np.array([0, 0, 1])
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)
        psid = np.zeros(2)
        t_end_takeoff = t
    
    return Xd, Xd_dot, Xd_2dot, psid, t_end_takeoff

def adapt_amax(a_max, T_run, K_amax, X, Xd):
    a_max_dot = -K_amax*(Xd[2]-X[2])
    a_max = a_max + a_max_dot*T_run
    return a_max

def land(T_run, t_land, X, X_land):
    Xd = np.array([X_land[0], X_land[1], 0.05])
    Xd_dot = np.zeros(3)
    Xd_2dot = np.zeros(3)
    psid = np.zeros(2)
    if X[2] <= 0.15 or t_land > 0.0:
        t_land += T_run
    return Xd, Xd_dot, Xd_2dot, psid, t_land

def planejador(t, X, T, T_fim, T_run, t_end_takeoff, fase, wp, t_wp, tipo="lemniscata"):
    if tipo == "posicionamento":
        Xd = np.array([0.0, 0.0, 1.0])
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)
        return Xd, Xd_dot, Xd_2dot, fase, T_fim, wp, t_wp
    elif tipo == "waypoints":
        w1, w2, w3, w4, w5 = (np.array([-1.0, 1.0, 1.0]),
            np.array([-1.0, -1.0, 1.0]),
            np.array([ 1.0,  1.0, 1.0]),
            np.array([ 1.0, -1.0, 1.0]),
            np.array([ 1.5,  0.0, 1.0]),
        )
        waypoints = [w1, w2, w3, w4, w1, w3, w5, w4, w2]
        Xd = waypoints[wp]
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)
        if np.sqrt((Xd[0] - X[0])**2 + (Xd[1] - X[1])**2) < 0.1:
            t_wp += T_run
            if t_wp >= 4.0 and wp < len(waypoints) - 1:
                wp += 1
                t_wp = 0.0
                Xd = waypoints[wp]
        else:
            t_wp = 0.0
    else:
        if T > 6.5:
            w = (2 * np.pi) / T
            fase = w * (t - t_end_takeoff)
        elif T_fim > T:
            T_fim = max(T, T_fim - 0.01)
            w = (2 * np.pi) / T_fim
            fase = fase + w * T_run
        else:
            w = (2 * np.pi) / T
            fase = fase + w * T_run
        Xd = np.array([np.sin(fase), np.sin(2 * fase), 1 + 0.25 * np.sin(4 * fase)])
        Xd_dot = np.array([np.cos(fase) * w, np.cos(2 * fase) * 2 * w, 0.25 * np.cos(4 * fase) * 4 * w])
        Xd_2dot = np.array([-np.sin(fase) * w**2, -np.sin(2 * fase) * 4 * w**2, -0.25 * np.sin(4 * fase) * 16 * w**2])

    return Xd, Xd_dot, Xd_2dot, fase, T_fim, wp, t_wp


# =============================================================================
# SIMULAÇÃO
# =============================================================================
def simular(trajetoria="lemniscata", controle="icuas", animar=True, escala_atitude=1.0):
    
    flying = {"is_flying": False}

    def cb_is_flying(msg):
        flying["is_flying"] = bool(msg.data)

    rospy.Subscriber("/cf1/crazyflieIsFlying", Bool, cb_is_flying, queue_size=1)

    pub = rospy.Publisher("/cf1/cmd_vel", Twist, queue_size=1)
    msg = Twist()
    rospy.sleep(0.5) 

    pose = {"pose": None}

    def cb_pose(msg):
        pose["pose"] = msg

    rospy.Subscriber("/natnet_ros/cf1/pose", PoseStamped, cb_pose, queue_size=1)

    while pose["pose"] is None and not rospy.is_shutdown():
        time.sleep(0.02)

    # timers
    T_exp = 900.0       # Tempo de experimento
    T_run = 1.0 / 30.0  # Período do experimento
    T_draw = 0.0
    idle_time = 2
    takeoff_time = idle_time + 6
    land_time = T_exp - 10.0
    t_end_takeoff = 0
    wp = 0
    t_wp = 0.0
    t_land = 0.0
    t_corpo = time.perf_counter()
    t_run = time.perf_counter()
    tempo = []

    # Equivalente a: J = vrjoystick(1);
    pygame.init()
    pygame.joystick.init()
    J = pygame.joystick.Joystick(0) 
    J.init()

    pousar = False

    # Estados
    X = np.zeros(3)
    X_dot = np.zeros(3)
    X_2dot = np.zeros(3)
    X_inicial = np.zeros(3)
    X_ant = np.array([0,0,0])
    X_dot_ant = np.array([0,0,0])   
    X_2dot_ant = np.array([0,0,0])  
    X_land = None
    psi = 0.0
    nuo = np.zeros(2)
    R = np.diag([1,1,1])
    Ro = np.diag([1,1,1])
    p_ref, q_ref, r_ref = 0, 0, 0 
    phi, theta, psi = 0, 0, 0
    alfa = 0.5

    # Parametros
    # w = (2*np.pi) / T     # Frequência da trajetória (5° = 2pi/13; 20° = 2pi/7.13; 35° = 2pi/6.2; 45° = 2pi/5.55)
    T = 5.55 # Periodo da trajetória
    T_fim = T + 10
    fase = 0
    X_ant = np.zeros(3)   
    psi_max = np.deg2rad(100)
    a_max = 20.0   # Aceleração máx. (m/s²) -> 60k PWM
    pwm_max = 60000              # Limite superior de PWM no Crazyflie real
    rate_max = np.deg2rad(300.0) # Limite das taxas angulares p, q, r (300°/s em rad/s)

    # Ganhos
    Kd = np.diag([2.5, 3.0, 2.5])
    Kp = np.diag([3.0, 3.0, 3.0])
    Kr = 10.0
    K_phi, K_theta, K_psi = 5.0, 5.0, 5.0
    K_amax = 2.0

    tempo = []
    pd, pr = [], []
    pveld, pvelr = [], []
    paccd, paccr = [], []
    pu, pu_drone, pibks, patt = [], [], [], []
    ppsid, ppsir = [], []
    pamax, pthrust = [], []

    # Figura de animação
    if animar:
        plt.ion()
        fig = plt.figure("Simulação")
        ax = fig.add_subplot(111, projection="3d")
    l = 0.22  # meia-envergadura dos braços na animação (m)

    rospy.wait_for_service("/cf1/arm")
    armar_srv = rospy.ServiceProxy("/cf1/arm", SetBool)

    resp = armar_srv(True)  # equivale a: rosservice call /cf1/arm "data: true"
    print("Armado:", resp.success, resp.message)

    
    t_exp = t_run = time.perf_counter()
    try:
        while (time.perf_counter() - t_exp) < T_exp and not rospy.is_shutdown():
            dt = time.perf_counter() - t_run
            if dt >= T_run:
                freq = time.perf_counter()
                t = time.perf_counter() - t_exp
                tempo.append(t)
                t_run = time.perf_counter()
                
                X_ant = X.copy()
                X_dot_ant = X_dot.copy()
                X_2dot_ant = X_2dot.copy()

                p = pose["pose"].pose

                X = np.array([p.position.x, p.position.y, p.position.z])

                q = p.orientation
                rot = Rotation.from_quat([q.x, q.y, q.z, q.w])

                psi, theta, phi = rot.as_euler("zyx")  # equivalente ao quat2eul (radianos)

                X_dot = alfa * ((X - X_ant) / dt) + (1 - alfa) * X_dot_ant

                X_2dot = alfa * ((X_dot - X_dot_ant) / dt) + (1 - alfa) * X_2dot_ant


                pygame.event.pump()  # obrigatório para atualizar as leituras do controle
                Analog = [J.get_axis(i) for i in range(J.get_numaxes())]       # [-1.0, 1.0]
                Digital = [J.get_button(i) for i in range(J.get_numbuttons())]  # 0 ou 1
                


                # ---------------- PLANEJADOR DE MOVIMENTO ----------------
                if t < takeoff_time:
                    Xd, Xd_dot, Xd_2dot, psid, t_end_takeoff = takeoff(t, X_inicial)
                    if t > 5:
                        a_max = adapt_amax(a_max, T_run, K_amax, X, Xd)
                elif t >= land_time or pousar == True:
                    if X_land is None:
                        X_land = X.copy() 
                    Xd, Xd_dot, Xd_2dot, psid, t_land = land(T_run, t_land, X, X_land)
                else:
                    Xd, Xd_dot, Xd_2dot, fase, T_fim, wp, t_wp = planejador(t, X, T, T_fim, T_run, t_end_takeoff, fase, wp, t_wp, trajetoria)


                # Orientação desejada
                psid = np.array([np.arctan2(Xd_dot[1], Xd_dot[0]), 0.0])

                pd.append(Xd.copy())
                pveld.append(Xd_dot.copy()) 
                paccd.append(Xd_2dot.copy())
                ppsid.append(psid[0])

                # ---------------- LEI DE CONTROLE ----------------
                X_2dot_ref = Xd_2dot + Kd@(Xd_dot-X_dot) + Kp@(Xd - X)

                if trajetoria == "waypoints":
                    X_2dot_ref = np.clip(X_2dot_ref, -2.0, 2.0)
                
                if controle == "icuas":
                    # Kw = np.array([[0, -r_ref, q_ref], [r_ref, 0, -p_ref], [-q_ref, p_ref, 0]])
                    # R = Ro @ expm(Kw*T_run)
                    # Ro = R 

                    cpsi, spsi = np.cos(psi), np.sin(psi)
                    cphi, sphi = np.cos(phi), np.sin(phi)
                    ctheta, stheta = np.cos(theta), np.sin(theta)

                    R = np.array([[cpsi*ctheta, cpsi*stheta*sphi - spsi*cphi, cpsi*stheta*cphi + spsi*sphi],
                                [spsi*ctheta, spsi*stheta*sphi + cpsi*cphi, spsi*stheta*cphi - cpsi*sphi],
                                [-stheta, ctheta*sphi, ctheta*cphi]])
                    
                    thrust_ref = (X_2dot_ref[2] + 9.81) / (max(np.cos(phi) * np.cos(theta),0.5))

                    A_inv = np.linalg.pinv(np.array([[-R[0,1], R[0,0]], [-R[1,1], R[1,0]]]))

                    R13_d = X_2dot_ref[0] / max(thrust_ref,0.1)
                    R23_d = X_2dot_ref[1] / max(thrust_ref,0.1)
                    R_dot13 = Kr * (R13_d - R[0, 2])
                    R_dot23 = Kr * (R23_d - R[1, 2])

                    p_ref = A_inv[0,0]*R_dot13 + A_inv[0,1]*R_dot23
                    q_ref = A_inv[1,0]*R_dot13 + A_inv[1,1]*R_dot23

                    B_inv = np.linalg.pinv(np.array([[1, 0, -np.sin(theta)],[0, np.cos(phi), np.cos(theta)*np.sin(phi)],[0, -np.sin(phi), np.cos(phi)*np.cos(theta)]]))

                    theta_dot = B_inv[1,0]*p_ref + B_inv[1,1]*q_ref + B_inv[1,2]*r_ref

                    psi_til = psid[0] - psi 
                    # Filtro para otimização de caminho para orientação
                    if abs(psi_til) > np.pi:
                        psi_til = psi_til - np.sign(psi_til) * 2 * np.pi

                    psi_dot_ref = psid[1] + K_psi * psi_til       # Vel. de referência em psi
                    psi_dot_ref = sat(psi_dot_ref, psi_max)       # Limitador em psi (rad/s)

                    r_ref = -np.sin(phi)*theta_dot + np.cos(phi)*np.cos(theta)*psi_dot_ref
                    p_ref, q_ref, r_ref = sat(p_ref, rate_max), sat(q_ref, rate_max), sat(r_ref,rate_max)
                
                if controle=="linear":

                    R = np.array([[np.cos(psi), -np.sin(psi), 0],[np.sin(psi), np.cos(psi), 0], [0, 0, 1]])

                    acc_b = R.T @ X_2dot_ref

                    thrust_ref = (X_2dot_ref[2] + 9.81) / (max(np.cos(phi) * np.cos(theta),0.5))

                    phid = -acc_b[1]/thrust_ref
                    thetad = acc_b[0]/thrust_ref

                    phi_dot_ref = K_phi*(phid - phi)
                    theta_dot_ref = K_theta*(thetad - theta)
                    psi_til = psid[0] - psi 
                    # Filtro para otimização de caminho para orientação
                    if abs(psi_til) > np.pi:
                        psi_til = psi_til - np.sign(psi_til) * 2 * np.pi
                    psi_dot_ref = psid[1] + K_psi * psi_til       # Vel. de referência em psi
                    psi_dot_ref = sat(psi_dot_ref, psi_max)       # Limitador em psi (rad/s)
                    p_ref, q_ref, r_ref = sat(phi_dot_ref, rate_max), sat(theta_dot_ref, rate_max), sat(psi_dot_ref,rate_max)
                    
                
                # SEGURANÇA
                if abs(Analog[0]) > 0.1 or abs(Analog[3]) > 0.1 or abs(Analog[4]) > 0.1:
                    p_ref = 0.5*Analog[3]
                    q_ref = -0.5*Analog[4]
                    r_ref = -0.5*Analog[0]
                
                if abs(Analog[1]) > 0.1:
                    X_2dot_ref[2] = Analog[1]
                
                if Digital[0] == 1:
                    pousar = True
                    print("Pouso solicitado pelo Joystick")
                
                if Digital[1] == 1:
                    for _ in range(10):
                        pub.publish(Twist())
                        time.sleep(0.02)
                        print("Motores desligados pelo Joystick")
                    break
                
                if np.sum(np.abs(X - X_ant)) == 0:
                    if (time.perf_counter() - t_corpo) > 0.5:
                        pousar = True
                        print("Corpo perdio por 500ms")

                else:
                    t_corpo = time.perf_counter()
                
                if np.abs(X[0]) > 2.0 or np.abs(X[1]) > 1.5 or np.abs(X[2]) > 1.5:
                    pousar = True
                    print("Bateu na parede virtual")

                # thrust_ref = (X_2dot_ref[2] + 9.81) / (max(np.cos(phi) * np.cos(theta),0.5))
                
                # thrust_ref = min(max(thrust_ref,0), 18)

                if t_land >= 3.0:
                    p_ref, q_ref, r_ref, thrust_ref = 0.0, 0.0, 0.0, 0.0
                
                thrust_pwm = thrust_ref * (pwm_max / a_max)

                thrust_pwm = min(max(thrust_pwm, 0), 60000)

                
                u = np.array([thrust_ref, p_ref, q_ref, r_ref])
                u_drone = np.array([thrust_pwm, np.rad2deg(p_ref), np.rad2deg(q_ref), np.rad2deg(r_ref)])  

                thrust_exec = (X_2dot[2] + 9.81)/(np.cos(theta)*np.cos(phi))
                
                
                # ---------------- SIMULAÇÃO ----------------
                if animar:
                    if controle == "icuas":
                        phi = np.arctan2(R[2,1], R[2,2])
                        theta = -np.arcsin(R[2,0])
                        psi = np.arctan2(R[1,0], R[0,0])
                        X_2dot = thrust_ref * (R @ np.array([0.0, 0.0, 1.0])) - np.array([0.0, 0.0, 9.81])
                    
                    if controle == "linear":
                        phi = phi + p_ref * T_run
                        theta = theta + q_ref * T_run
                        psi = psi + r_ref * T_run
                        X_2dot[:2] = R[:2, :2] @ (thrust_ref * np.array([theta, -phi]))
                        X_2dot[2] = thrust_ref * np.cos(phi) * np.cos(theta) - 9.81

                    X_dot = X_dot + X_2dot * T_run
                    X = X + X_dot * T_run

                if X[2] <= 0.0 and X_dot[2] < 0.0:
                    X[2] = 0.0
                    X_dot[:] = 0.0  # apoia no chão e zera a velocidade

                pr.append(X.copy())
                pvelr.append(X_dot.copy())
                patt.append([phi, theta, psi])
                ppsir.append(psi)
                pu.append(u.copy())
                pu_drone.append(u_drone.copy())
                paccr.append(X_2dot.copy())
                pamax.append(a_max)
                pthrust.append(thrust_exec)

                if t_land >= 8.0:
                    break 
                
                if t < idle_time:
                    thrust_pwm, p_ref, q_ref, r_ref = 0.0, 0.0, 0.0, 0.0

                if not animar:
                
                    print(np.round(np.array([thrust_pwm, p_ref, q_ref, r_ref]), 2))
                    
                    msg.linear.z  = float(thrust_pwm)
                    msg.angular.x = float(p_ref)
                    msg.angular.y = float(q_ref)
                    msg.angular.z = float(r_ref) 

                    pub.publish(msg)

                # ---------------- Animação ----------------
                T_draw += T_run
                if animar and T_draw > 0.25:
                    theta_real = theta
                    phi_real = phi
                    pd_arr = np.column_stack(pd)
                    pr_arr = np.column_stack(pr)
                    ax.cla()
                    ax.plot(pd_arr[0], pd_arr[1], pd_arr[2], "b--", lw=1)
                    ax.plot(pr_arr[0], pr_arr[1], pr_arr[2], "g", lw=1)
                    desenhar_quadrimotor(
                        ax, X, psi,
                        theta_real * escala_atitude,
                        phi_real * escala_atitude,
                        l=l,
                    )
                    ax.plot([Xd[0]], [Xd[1]], [Xd[2]], "b*")
                    ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.set_zlim(0, 2)
                    ax.set_box_aspect([1, 1, 0.5])
                    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
                    ax.set_title(
                        f"t = {t:4.1f} s | roll = {np.rad2deg(phi_real):+5.1f}°  "
                        f"pitch = {np.rad2deg(theta_real):+5.1f}°  "
                        f"yaw = {np.rad2deg(psi):+6.1f}°"
                    )
                    T_draw = 0.0
                    plt.pause(0.001)
            
            else:
                time.sleep(0.0005) 

    except KeyboardInterrupt:
            print("\nInterrompido pelo usuário (Ctrl+C).")
    finally:
        t_desliga = time.perf_counter()
        while flying["is_flying"] and (time.perf_counter() - t_desliga) < 5.0:
            pub.publish(Twist())
            time.sleep(0.02)

        for _ in range(10):
            pub.publish(Twist())
            time.sleep(0.02)

        try:
            armar_srv(False)
        except rospy.ServiceException:
            pass

        rospy.signal_shutdown("Fim do experimento")
    

    if animar:
                plt.ioff()

    return dict(
    tempo=np.asarray(tempo),
    pd=np.column_stack(pd), pr=np.column_stack(pr),
    pveld=np.column_stack(pveld), pvelr=np.column_stack(pvelr),
    paccd=np.column_stack(paccd), paccr=np.column_stack(paccr),
    pu=np.column_stack(pu), pu_drone=np.column_stack(pu_drone),
    pibks=np.zeros((4, len(tempo))), patt=np.column_stack(patt),
    ppsid=np.asarray(ppsid), ppsir=np.asarray(ppsir),
    pamax=np.asarray(pamax),
    pthrust=np.asarray(pthrust),
    a_max=a_max, pwm_max=pwm_max, rate_max=rate_max,
)
        

# =============================================================================
# GRÁFICOS
# =============================================================================
def plotar(r):
    tempo = r["tempo"]
    pd, pr = r["pd"], r["pr"]
    pveld, pvelr = r["pveld"], r["pvelr"]
    paccd, paccr = r["paccd"], r["paccr"]
    ppsid, ppsir = r["ppsid"], r["ppsir"]
    pu = r["pu"]
    pu_drone = r.get("pu_drone")
    patt = r.get("patt")
    pamax = r.get("pamax")
    pthrust = r.get("pthrust")
    a_max = r.get("a_max", 20.0)
    pwm_max = r.get("pwm_max", 60000)
    rate_max = r.get("rate_max", np.deg2rad(300.0))

    er = pd - pr                                        # Erros de posicionamento (x, y, z)
    err = (ppsid - ppsir + np.pi) % (2 * np.pi) - np.pi # Erro de guinada em [-pi, pi]
    d_xy = np.sqrt(er[0]**2 + er[1]**2)                 # Erro euclidiano no plano xy
    d_3d = np.linalg.norm(er, axis=0)                   # Erro euclidiano 3D
    print(f"Erro euclidiano xy: médio = {d_xy.mean():.4f} m, máximo = {d_xy.max():.4f} m")
    print(f"Erro euclidiano 3D: médio = {d_3d.mean():.4f} m, máximo = {d_3d.max():.4f} m")
    if pu_drone is not None:
        max_rate_deg = np.max(np.abs(pu_drone[1:4]))
        print(f"Pico de comando: PWM = {int(pu_drone[0].max())} / {pwm_max} "
              f"(T_ref = {pu[0].max():.2f} / {a_max:.2f} m/s²) | "
              f"|rate| máx = {max_rate_deg:.1f} / {np.rad2deg(rate_max):.0f} °/s")

    # 1. Trajetória 3D
    fig = plt.figure("Trajetória 3D", figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(pd[0], pd[1], pd[2], "b--", lw=1.2, label="Desejada")
    ax.plot(pr[0], pr[1], pr[2], "g", lw=1.2, label="Realizada")
    ax.plot([pr[0, 0]], [pr[1, 0]], [pr[2, 0]], "go", markersize=6, label="Início")
    ax.plot([pr[0, -1]], [pr[1, -1]], [pr[2, -1]], "rs", markersize=6, label="Fim")
    ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.set_zlim(0, 2)
    ax.set_box_aspect([1, 1, 0.5])
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
    ax.set_title("Trajetória 3D")
    ax.legend()

    # 2. Posição vs. Tempo (x, y, z)
    fig, axs = plt.subplots(3, 1, num="Posição vs. Tempo", sharex=True, figsize=(9, 6))
    for i, (a, eixo) in enumerate(zip(axs, "xyz")):
        a.plot(tempo, pr[i], "r", lw=1.2, label="Posição realizada")
        a.plot(tempo, pd[i], "b--", lw=1.2, label="Posição desejada")
        a.set_ylabel(f"Posição em {eixo} (m)")
        a.legend(loc="upper right")
        a.grid(True)
    axs[0].set_title("Posição vs. Tempo")
    axs[-1].set_xlabel("Tempo (s)")

    # 3. Atitude (Ângulos de Euler) vs. Tempo (phi, theta, psi)
    if patt is not None:
        fig, axs = plt.subplots(3, 1, num="Atitude vs. Tempo", sharex=True, figsize=(9, 6))
        axs[0].plot(tempo, np.rad2deg(patt[0]), "r", lw=1.2, label="Rolagem realizada (φ)")
        axs[0].set_ylabel("Rolagem φ (°)")
        axs[0].legend(loc="upper right"); axs[0].grid(True)

        axs[1].plot(tempo, np.rad2deg(patt[1]), "r", lw=1.2, label="Arfagem realizada (θ)")
        axs[1].set_ylabel("Arfagem θ (°)")
        axs[1].legend(loc="upper right"); axs[1].grid(True)

        axs[2].plot(tempo, np.rad2deg(patt[2]), "r", lw=1.2, label="Guinada realizada (ψ)")
        axs[2].plot(tempo, np.rad2deg(ppsid), "b--", lw=1.2, label="Guinada desejada (ψ_d)")
        axs[2].set_ylabel("Guinada ψ (°)")
        axs[2].legend(loc="upper right"); axs[2].grid(True)

        axs[0].set_title("Atitude (Ângulos de Euler) vs. Tempo")
        axs[-1].set_xlabel("Tempo (s)")

    # 4. Velocidade vs. Tempo (vx, vy, vz)
    fig, axs = plt.subplots(3, 1, num="Velocidade vs. Tempo", sharex=True, figsize=(9, 6))
    for i, (a, eixo) in enumerate(zip(axs, "xyz")):
        a.plot(tempo, pvelr[i], "r", lw=1.2, label="Velocidade realizada")
        a.plot(tempo, pveld[i], "b--", lw=1.2, label="Velocidade desejada")
        a.set_ylabel(f"Velocidade em {eixo} (m/s)")
        a.legend(loc="upper right")
        a.grid(True)
    axs[0].set_title("Velocidade Linear vs. Tempo")
    axs[-1].set_xlabel("Tempo (s)")

    # 5. Aceleração vs. Tempo (ax, ay, az)
    fig, axs = plt.subplots(3, 1, num="Aceleração vs. Tempo", sharex=True, figsize=(9, 6))
    for i, (a, eixo) in enumerate(zip(axs, "xyz")):
        a.plot(tempo, paccr[i], "r", lw=1.2, label="Aceleração realizada")
        a.plot(tempo, paccd[i], "b--", lw=1.2, label="Aceleração desejada")
        a.set_ylabel(f"Aceleração em {eixo} (m/s²)")
        a.legend(loc="upper right")
        a.grid(True)
    axs[0].set_title("Aceleração Linear vs. Tempo")
    axs[-1].set_xlabel("Tempo (s)")

    # 6. Erros de Rastreamento vs. Tempo
    fig, axs = plt.subplots(5, 1, num="Erros de Rastreamento", sharex=True, figsize=(9, 8))
    dados_erro = [
        (er[0], "b", "Erro em x (m)"),
        (er[1], "r", "Erro em y (m)"),
        (er[2], "k", "Erro em z (m)"),
        (d_3d, "m", "‖e_pos‖ 3D (m)"),
        (err, "c", "Erro em ψ (rad)"),
    ]
    for a, (y, cor, lab) in zip(axs, dados_erro):
        a.plot(tempo, y, cor, lw=1.2)
        a.set_ylabel(lab)
        a.grid(True)
    axs[0].set_title("Erros de Rastreamento vs. Tempo")
    axs[-1].set_xlabel("Tempo (s)")

    # 7. Esforço de Controle (T_ref/PWM, p_ref, q_ref, r_ref)
    fig, axs = plt.subplots(4, 1, num="Esforço de Controle", sharex=True, figsize=(9, 7.5))
    ganho_pwm = pwm_max / a_max
    axs[0].plot(tempo, pu[0], "b", lw=1.2, label="Comando")
    if pu[0].max() >= 0.7 * a_max:
        axs[0].axhline(a_max, color="r", ls="--", lw=1.0, label=f"Limite ({pwm_max // 1000}k PWM)")
        axs[0].legend(loc="upper right")
    axs[0].set_ylabel("T_ref (m/s²)")
    axs[0].grid(True)
    eixo_pwm = axs[0].secondary_yaxis(
        "right",
        functions=(lambda t: t * ganho_pwm, lambda p: p / ganho_pwm),
    )
    eixo_pwm.set_ylabel("PWM")

    rate_lim_deg = np.rad2deg(rate_max)
    for idx, (sinal, nome) in enumerate(zip(pu[1:4], ["p_ref", "q_ref", "r_ref"]), start=1):
        axs[idx].plot(tempo, sinal, "b", lw=1.2, label="Comando")
        if np.max(np.abs(sinal)) >= 0.7 * rate_max:
            axs[idx].axhline(rate_max, color="r", ls="--", lw=1.0, label=f"±{rate_lim_deg:.0f} °/s")
            axs[idx].axhline(-rate_max, color="r", ls="--", lw=1.0)
            axs[idx].legend(loc="upper right")
        axs[idx].set_ylabel(f"{nome} (rad/s)")
        axs[idx].grid(True)
        eixo_deg = axs[idx].secondary_yaxis("right", functions=(np.rad2deg, np.deg2rad))
        eixo_deg.set_ylabel("°/s")

    axs[0].set_title("Esforço de Controle vs. Tempo")
    axs[-1].set_xlabel("Tempo (s)")

    # 8. Adaptação de a_max vs. Tempo
    if pamax is not None and len(pamax) > 0:
        fig, ax = plt.subplots(1, 1, num="a_max vs. Tempo", figsize=(9, 3.8))
        ax.plot(tempo, pamax, "b", lw=1.5, label=f"a_max (final = {pamax[-1]:.2f} m/s²)")
        ax.set_title("Adaptação de a_max vs. Tempo")
        ax.set_xlabel("Tempo (s)")
        ax.set_ylabel("a_max (m/s²)")
        ax.legend(loc="upper right")
        ax.grid(True)

    # 9. Empuxo Enviado (thrust_ref) vs. Realizado (thrust_exec)
    if pthrust is not None and len(pthrust) > 0:
        fig, axs = plt.subplots(2, 1, num="Empuxo Enviado vs. Realizado", sharex=True, figsize=(9, 5.5))
        axs[0].plot(tempo, pthrust, "r", lw=1.2, label="Realizado (thrust_exec)")
        axs[0].plot(tempo, pu[0], "b--", lw=1.2, label="Enviado (thrust_ref)")
        axs[0].set_title("Empuxo Enviado vs. Realizado")
        axs[0].set_ylabel("Empuxo (m/s²)")
        axs[0].legend(loc="upper right")
        axs[0].grid(True)

        axs[1].plot(tempo, pu[0] - pthrust, "k", lw=1.2)
        axs[1].set_ylabel("Erro (ref - exec) (m/s²)")
        axs[1].set_xlabel("Tempo (s)")
        axs[1].grid(True)

    for num in plt.get_fignums():
        plt.figure(num).tight_layout()
    plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Simulação Crazyflie INDI/IBKS")
    parser.add_argument("--trajetoria", default="lemniscata",
                        choices=["lemniscata", "waypoints", "posicionamento"])
    parser.add_argument("--controle", default="icuas",
                        choices=["linear", "icuas"])
    parser.add_argument("--sem-animacao", action="store_true",
                        help="Desativa a animação 3D durante a simulação")
    parser.add_argument("--escala-atitude", type=float, default=1.0,
                        help="Fator visual para ampliar pitch/roll na animação (padrão: 1.0)")
    parser.add_argument("--a-max", type=float, default=None,
                        help="Aceleração específica máxima (m/s²) correspondente a 60k PWM")
    args = parser.parse_args()

    resultados = simular(args.trajetoria, args.controle, animar=not args.sem_animacao,
                         escala_atitude=args.escala_atitude,
                        )
    plotar(resultados)

