#!/usr/bin/env python3
"""Simulação offline e voo real (ROS Noetic) para controle de Crazyflie.

Modo padrão (animar=True):
    Executa a simulação física offline com animação 3D e geração dos gráficos,
    sem depender de ROS, OptiTrack ou joystick.

Modo --sem-animacao (animar=False):
    Troca automaticamente para o modo de voo real via ROS Noetic + OptiTrack
    (/natnet_ros/<cf>/pose, /<cf>/cmd_vel, /<cf>/arm, /<cf>/crazyflieIsFlying)
    e leitura opcional de joystick via pygame.
"""

import argparse
import csv
from datetime import datetime
import os
import sys
import time


def usar_venv_do_projeto():
    """Reexecuta o script com a .venv local quando executado fora do Docker."""
    if os.environ.get("CRAZYFLIE_SEM_REEXEC") == "1":
        return
    if sys.prefix != sys.base_prefix:
        return
    venv_python = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), ".venv", "bin", "python"
    )
    if os.path.exists(venv_python):
        os.execv(venv_python, [venv_python] + sys.argv)


usar_venv_do_projeto()

import matplotlib

if not os.environ.get("MPLBACKEND") and os.environ.get("DISPLAY"):
    matplotlib.use("TkAgg")

import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation


# =============================================================================
# FUNÇÕES AUXILIARES E GEOMETRIA
# =============================================================================
def sat(x, xmin, xmax):
    """Satura valor escalar ou array no intervalo [xmin, xmax]."""
    return np.clip(x, xmin, xmax)


def rotacao_zyx(phi, theta, psi):
    """Retorna a matriz de rotação R = Rz(psi) @ Ry(theta) @ Rx(phi)."""
    return Rotation.from_euler("zyx", [psi, theta, phi]).as_matrix()


def desenhar_quadrimotor(ax, X, R, l=0.22):
    """Desenha os 4 braços em configuração X, rotores e eixos do corpo."""
    # Pontas dos braços em X no referencial do corpo:
    # M4 frente-esq (+45°), M1 frente-dir (-45°), M3 trás-esq (+135°), M2 trás-dir (-135°)
    ang = np.deg2rad([45.0, -45.0, 135.0, -135.0])
    pontas = [X + R @ np.array([l * np.cos(a), l * np.sin(a), 0.0]) for a in ang]

    # Dois braços cruzando no centro (frente-esq <-> trás-dir, frente-dir <-> trás-esq)
    for i, j in [(0, 3), (1, 2)]:
        ax.plot(
            [pontas[i][0], pontas[j][0]],
            [pontas[i][1], pontas[j][1]],
            [pontas[i][2], pontas[j][2]],
            "k-",
            lw=2.0,
        )

    # Rotores: vermelhos na frente, azuis atrás
    for i, cor in [(0, "r"), (1, "r"), (2, "b"), (3, "b")]:
        ax.plot(
            [pontas[i][0]],
            [pontas[i][1]],
            [pontas[i][2]],
            marker="o",
            color=cor,
            markersize=5,
        )

    # Eixo frontal (+x_b) e eixo de empuxo (+z_b) para evidenciar atitude
    frente = X + R @ np.array([l * 1.15, 0.0, 0.0])
    empuxo = X + R @ np.array([0.0, 0.0, l * 0.9])
    ax.plot([X[0], frente[0]], [X[1], frente[1]], [X[2], frente[2]], "r-", lw=1.5)
    ax.plot([X[0], empuxo[0]], [X[1], empuxo[1]], [X[2], empuxo[2]], "m-", lw=1.5)


# =============================================================================
# PLANEJAMENTO E CONTROLE DE TRAJETÓRIA
# =============================================================================
def takeoff(t, X_inicial):
    t_end_takeoff = 8.0
    if t < 5.0:
        Xd = np.array([X_inicial[0], X_inicial[1], 0.7])
    else:
        Xd = np.array([0.0, 0.0, 1.0])
    Xd_dot = np.zeros(3)
    Xd_2dot = np.zeros(3)
    psid = np.array([0.0, 0.0])
    return Xd, Xd_dot, Xd_2dot, psid, t_end_takeoff


def adapt_amax(a_max, dt, K_amax, X, Xd):
    a_max_dot = -K_amax*(Xd[2]-X[2])
    return float(a_max + a_max_dot*dt)


def land(dt, t_land, X, X_land):
    Xd = np.array([X_land[0], X_land[1], 0.05])
    Xd_dot = np.zeros(3)
    Xd_2dot = np.zeros(3)
    psid = np.array([0.0, 0.0])
    if X[2] <= 0.15 or t_land > 0.0:
        t_land += dt
    return Xd, Xd_dot, Xd_2dot, psid, t_land

def freqmax(tilt_max):
    if tilt_max < 5 or tilt_max > 60:
        raise ValueError("O valor de inclinação desejado não corresponde ao limite permitido."
                         "Por favor selecione um valor entre 5.0 e 60.0")
    tilt_max = np.deg2rad(tilt_max)
    omega = np.sqrt((9.81*np.tan(tilt_max))/4.1)
    return float((2*np.pi)/omega), float(((2*np.pi)/omega)+15)

def planejador(t, X, T, T_fim, dt, t_end_takeoff, fase, wp, t_wp, tipo="lemniscata"):

    if tipo == "hover":
        Xd = np.array([0.0, 0.0, 1.0])
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)

    elif tipo == "waypoints":
        w1 = np.array([0.0, 0.0, 1.0])
        w2 = np.array([1.0, 1.0, 1.0])
        w3 = np.array([-1.0, 1.0, 1.0])
        w4 = np.array([-1.0, -1.0, 1.0])
        w5 = np.array([1.0, -1.0, 1.0])
        waypoints = [w1, w2, w3, w4, w5]
        if wp >= len(waypoints):
            wp = 0
        Xd = waypoints[wp].copy()
        Xd_dot = np.zeros(3)
        Xd_2dot = np.zeros(3)
        if np.linalg.norm(X - Xd) < 0.2:
            t_wp += dt
            if t_wp >= 5.0:
                wp = (wp + 1) % len(waypoints)
                t_wp = 0.0
        else:
            t_wp = 0.0
    
    elif tipo == "pringles":
        if T > 6.5:
            w = (2.0 * np.pi) / T
            fase = w * (t - t_end_takeoff)
        elif T_fim > T:
            T_fim = max(T, T_fim - 0.01)
            w = (2.0 * np.pi) / T_fim
            fase = fase + w * dt
        else:
            w = (2.0 * np.pi) / T
            fase = fase + w * dt
        Xd = np.array([np.sin(fase), np.cos(fase), 1.0 + 0.25*np.sin(2*fase)])
        Xd_dot = np.array([np.cos(fase)*w, -np.sin(fase)*w, 0.25*np.cos(2*fase)*2*w])
        Xd_2dot = np.array([-np.sin(fase)*w**2, -np.cos(fase)*w**2, -0.25*np.sin(2*fase)*4*w**2])

    else:  # lemniscata
        if T > 6.5:
            w = (2.0 * np.pi) / T
            fase = w * (t - t_end_takeoff)
        elif T_fim > T:
            T_fim = max(T, T_fim - 0.01)
            w = (2.0 * np.pi) / T_fim
            fase = fase + w * dt
        else:
            w = (2.0 * np.pi) / T
            fase = fase + w * dt
        Xd = np.array([np.sin(fase), np.sin(2.0 * fase), 1.0])
        Xd_dot = np.array([np.cos(fase) * w, np.cos(2.0 * fase) * 2.0 * w, 0.0])
        Xd_2dot = np.array([-np.sin(fase) * w**2, -np.sin(2.0 * fase) * 4.0 * w**2, 0.0])

    return Xd, Xd_dot, Xd_2dot, fase, T_fim, wp, t_wp


def calcular_controle(
    controle,
    X,
    X_dot,
    Xd,
    Xd_dot,
    Xd_2dot,
    psid,
    R,
    phi,
    theta,
    psi,
    Kd,
    Kp,
    Kr,
    K_phi,
    K_theta,
    K_psi,
    pwm_max,
    rate_max,
    r_ref
):
    """Calcula empuxo específico (m/s²) e taxas angulares (rad/s) de referência."""
    X_2dot_ref = Xd_2dot + Kd @ (Xd_dot - X_dot) + Kp @ (Xd - X)
    g = 9.81

    if controle == "linear":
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

        p_ref, q_ref, r_ref = sat(phi_dot_ref, -rate_max, rate_max), sat(theta_dot_ref, -rate_max, rate_max), sat(psi_dot_ref, -rate_max, rate_max)

        return float(thrust_ref), float(p_ref), float(q_ref), float(r_ref)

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
    psi_dot_ref = sat(psi_dot_ref, -rate_max, rate_max)      # Limitador em psi (rad/s)

    r_ref = -np.sin(phi)*theta_dot + np.cos(phi)*np.cos(theta)*psi_dot_ref
    
    p_ref, q_ref, r_ref = sat(p_ref, -rate_max, rate_max), sat(q_ref, -rate_max, rate_max), sat(r_ref, -rate_max, rate_max) 

    return float(thrust_ref), float(p_ref), float(q_ref), float(r_ref)


# =============================================================================
# JOYSTICK (COMPARTILHADO ENTRE SIMULAÇÃO E VOO REAL)
# =============================================================================
def _iniciar_joystick():
    """Inicializa pygame e o primeiro joystick disponível (opcional)."""
    try:
        import pygame
    except ImportError:
        print("[JOYSTICK] Aviso: 'pygame' não instalado; joystick desabilitado.")
        return None, None

    try:
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() > 0:
            joystick = pygame.joystick.Joystick(0)
            joystick.init()
            print(f"[JOYSTICK] Detectado: {joystick.get_name()}")
            return pygame, joystick
        print("[JOYSTICK] Nenhum joystick detectado; controle manual/botões desabilitados.")
        return pygame, None
    except Exception as exc:
        print(f"[JOYSTICK] Aviso ao inicializar joystick: {exc}")
        return None, None


def _ler_joystick(pygame_mod, joystick):
    """Lê eixos analógicos e botões digitais do joystick."""
    if pygame_mod is None or joystick is None:
        return [], []
    pygame_mod.event.pump()
    analog = [joystick.get_axis(i) for i in range(joystick.get_numaxes())]
    digital = [joystick.get_button(i) for i in range(joystick.get_numbuttons())]
    return analog, digital


def _finalizar_joystick(pygame_mod):
    """Encerra o subsistema pygame com segurança."""
    if pygame_mod is not None:
        try:
            pygame_mod.quit()
        except Exception:
            pass


# =============================================================================
# MODO REAL (ROS + OPTITRACK)
# =============================================================================
def _iniciar_voo_real(cf):
    """Inicializa ROS Noetic e tópicos/serviços do Crazyflie."""
    try:
        import rospy
        from geometry_msgs.msg import PoseStamped, Twist
        from std_msgs.msg import Bool
        from std_srvs.srv import SetBool
    except ImportError as exc:
        raise RuntimeError(
            "O modo --sem-animacao ativa o voo real via ROS Noetic, mas 'rospy' não está "
            "disponível neste Python. Execute dentro do container Docker ('./docker_noetic.sh') "
            "ou rode sem '--sem-animacao' para simulação offline."
        ) from exc

    if not rospy.core.is_initialized():
        rospy.init_node("crazyflie_controle", anonymous=True, disable_signals=True)

    flying = {"is_flying": False}
    pose = {"pose": None, "stamp": None}

    def cb_is_flying(msg_in):
        flying["is_flying"] = bool(msg_in.data)

    def cb_pose(msg_in):
        pose["pose"] = msg_in
        pose["stamp"] = time.perf_counter()

    rospy.Subscriber(f"/{cf}/crazyflieIsFlying", Bool, cb_is_flying, queue_size=1)
    rospy.Subscriber(f"/natnet_ros/{cf}/pose", PoseStamped, cb_pose, queue_size=1)
    pub = rospy.Publisher(f"/{cf}/cmd_vel", Twist, queue_size=1)
    rospy.sleep(0.5)

    print(f"[ROS] Aguardando primeira pose em /natnet_ros/{cf}/pose ...")
    while pose["pose"] is None and not rospy.is_shutdown():
        time.sleep(0.02)

    if rospy.is_shutdown():
        raise RuntimeError("ROS finalizado antes de receber a pose inicial.")

    rospy.wait_for_service(f"/{cf}/arm")
    armar_srv = rospy.ServiceProxy(f"/{cf}/arm", SetBool)
    resp = armar_srv(True)
    print(f"[ROS] /{cf}/arm -> Armado:", resp.success, resp.message)

    return {
        "rospy": rospy,
        "Twist": Twist,
        "flying": flying,
        "pose": pose,
        "pub": pub,
        "armar_srv": armar_srv,
    }


def _publicar_cmd(ctx, thrust_pwm, p_cmd, q_cmd, r_cmd):
    msg = ctx["Twist"]()
    msg.linear.z = float(thrust_pwm)
    msg.angular.x = float(p_cmd)
    msg.angular.y = float(q_cmd)
    msg.angular.z = float(r_cmd)
    ctx["pub"].publish(msg)


def _finalizar_voo_real(ctx, cf):
    """Envia rajada de comandos zerados e desarma o Crazyflie com segurança."""
    Twist = ctx["Twist"]
    pub = ctx["pub"]
    try:
        for _ in range(10):
            pub.publish(Twist())
            time.sleep(0.02)
    except Exception:
        pass
    try:
        resp = ctx["armar_srv"](False)
        print(f"[ROS] /{cf}/arm -> Desarmado:", resp.success, resp.message)
    except Exception as exc:
        print(f"[ROS] Falha ao desarmar /{cf}/arm: {exc}")


# =============================================================================
# LOOP PRINCIPAL (SIMULAÇÃO OFFLINE E VOO REAL)
# =============================================================================
def simular(
    trajetoria="hover",
    controle="icuas",
    animar=True,
    escala_atitude=1.0,
    a_max_inicial=None,
    duracao=None,
    cf="cf1",
    tilt_max=5.0,
):
    """Executa simulação offline (animar=True) ou voo real via ROS (--sem-animacao)."""
    voo_real = not animar

    # Temporizadores
    T_exp = float(duracao) if duracao is not None else (900.0 if voo_real else 60.0)
    T_run = 1.0 / 30.0
    idle_time = 2.0
    takeoff_time = idle_time + 6.0
    land_time = max(takeoff_time, T_exp - 8.0)
    t_end_takeoff = takeoff_time
    wp = 0
    t_wp = 0.0
    t_land = 0.0
    pousar = False

    # Estados iniciais
    X = np.zeros(3)
    X_dot = np.zeros(3)
    X_2dot = np.zeros(3)
    X_inicial = np.zeros(3)
    X_ant = np.zeros(3)
    X_dot_ant = np.zeros(3)
    X_2dot_ant = np.zeros(3)
    X_land = None
    R = np.eye(3)
    phi, theta, psi = 0.0, 0.0, 0.0
    alfa = 0.5

    # Parâmetros da trajetória e atuadores
    T, T_fim = freqmax(tilt_max)
    fase = 0.0
    psi_max = np.deg2rad(100.0)
    a_max = 20.0 if a_max_inicial is None else float(a_max_inicial)
    pwm_max = 60000
    rate_max = np.deg2rad(300.0)
    r_ref = 0.0

    # Ganhos
    Kd = np.diag([2.5, 3.0, 2.5])
    Kp = np.diag([3.0, 3.0, 3.0])
    Kr = 10.0
    K_phi, K_theta, K_psi = 5.0, 5.0, 5.0
    K_amax = 2.0

    # Registros
    tempo = []
    pd, pr = [], []
    pveld, pvelr = [], []
    paccd, paccr = [], []
    pu, pu_drone, patt = [], [], []
    ppsid, ppsir = [], []
    pamax, pthrust = [], []

    ctx_ros = None
    if voo_real:
        ctx_ros = _iniciar_voo_real(cf)
        p0 = ctx_ros["pose"]["pose"].pose
        X_inicial = np.array([p0.position.x, p0.position.y, p0.position.z])
        X = X_inicial.copy()
        X_ant = X.copy()
        q0 = p0.orientation
        psi, theta, phi = Rotation.from_quat([q0.x, q0.y, q0.z, q0.w]).as_euler("zyx")
        R = rotacao_zyx(phi, theta, psi)

    # Janela de animação 3D apenas quando animar=True e backend não-headless
    backend_interativo = not matplotlib.get_backend().lower().startswith("agg")
    fig, ax = (None, None)
    if animar and backend_interativo:
        plt.ion()
        fig = plt.figure("Simulação Crazyflie")
        ax = fig.add_subplot(111, projection="3d")
    l_braco = 0.22

    pygame_mod, joystick = _iniciar_joystick()
    pouso_anunciado = False

    t_exp = time.perf_counter()
    t_run = t_exp
    t_sim = 0.0

    try:
        while True:
            if voo_real:
                if ctx_ros["rospy"].is_shutdown():
                    break
                agora = time.perf_counter()
                if (agora - t_exp) >= T_exp:
                    break
                dt = agora - t_run
                if dt < T_run:
                    time.sleep(0.002)
                    continue
                t = agora - t_exp
                t_run = agora

                # Verifica perda de corpo rígido no OptiTrack
                stamp = ctx_ros["pose"]["stamp"]
                if stamp is None or (agora - stamp) > 0.5:
                    print("[ROS] Perda de corpo rígido no OptiTrack! Acionando pouso/corte.")
                    pousar = True

                # Leitura do OptiTrack
                X_ant = X.copy()
                X_dot_ant = X_dot.copy()
                X_2dot_ant = X_2dot.copy()

                p = ctx_ros["pose"]["pose"].pose
                X = np.array([p.position.x, p.position.y, p.position.z])
                q = p.orientation
                psi, theta, phi = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("zyx")
                R = rotacao_zyx(phi, theta, psi)

                X_dot = alfa * ((X - X_ant) / dt) + (1.0 - alfa) * X_dot_ant
                X_2dot = alfa * ((X_dot - X_dot_ant) / dt) + (1.0 - alfa) * X_2dot_ant

                # Segurança espacial (cerca virtual)
                if abs(X[0]) > 2.0 or abs(X[1]) > 1.5 or X[2] > 1.8:
                    print("[SEGURANÇA] Limite de parede virtual violado; acionando pouso.")
                    pousar = True
            else:
                dt = T_run
                t_sim += dt
                t = t_sim
                if t > T_exp:
                    break

            # Leitura compartilhada do joystick (botão 0 = pouso, botão 1 = corte emergência)
            analog, digital = _ler_joystick(pygame_mod, joystick)
            if len(digital) > 1 and digital[1]:
                print("[JOYSTICK] Corte de emergência acionado!")
                break
            if len(digital) > 0 and digital[2]:
                trajetoria = "hover"
                print("[JOYSTICK] Centralizando...")
            if len(digital) > 0 and digital[0]:
                pousar = True
                if not pouso_anunciado:
                    print("[JOYSTICK] Pouso solicitado pelo joystick.")
                    pouso_anunciado = True

            # ---------------- PLANEJADOR DE MOVIMENTO ----------------
            if t < idle_time:
                Xd = X_inicial.copy()
                Xd_dot = np.zeros(3)
                Xd_2dot = np.zeros(3)
                psid = np.array([0.0, 0.0])
            elif t < takeoff_time:
                Xd, Xd_dot, Xd_2dot, psid, t_end_takeoff = takeoff(t - idle_time, X_inicial)
                if (t - idle_time) > 5.0 and a_max_inicial is None:
                    a_max = adapt_amax(a_max, T_run, K_amax, X, Xd)
            elif t >= land_time or pousar:
                if X_land is None:
                    X_land = X.copy()
                Xd, Xd_dot, Xd_2dot, psid, t_land = land(T_run, t_land, X, X_land)
            else:
                Xd, Xd_dot, Xd_2dot, fase, T_fim, wp, t_wp = planejador(
                    t, X, T, T_fim, T_run, t_end_takeoff, fase, wp, t_wp, trajetoria
                    )

            # Orientação desejada tangente à velocidade (quando há movimento horizontal)
            if np.hypot(Xd_dot[0], Xd_dot[1]) > 1e-3:
                psid = np.array([np.arctan2(Xd_dot[1], Xd_dot[0]), 0.0])
            else:
                psid = np.array([0.0, 0.0])

            # ---------------- LEI DE CONTROLE ----------------
            if t < idle_time or t_land >= 2.0:
                thrust_ref = 0.0
                p_ref = 0.0
                q_ref = 0.0
                r_ref = 0.0
            else:
                thrust_ref, p_ref, q_ref, r_ref = calcular_controle(
                    controle,
                    X,
                    X_dot,
                    Xd,
                    Xd_dot,
                    Xd_2dot,
                    psid,
                    R,
                    phi,
                    theta,
                    psi,
                    Kd,
                    Kp,
                    Kr,
                    K_phi,
                    K_theta,
                    K_psi,
                    pwm_max,
                    rate_max,
                    r_ref
                )

                # Override manual pelos analógicos do joystick (deadzone 0.1)
                if len(analog) >= 5 and (
                    abs(analog[3]) > 0.1 or abs(analog[4]) > 0.1
                ):
                    p_ref = 0.25 * analog[3]
                    q_ref = -0.25 * analog[4]
                
                if len(analog) >= 6:
                    lt = (analog[2] + 1.0) * 0.5  
                    rt = (analog[5] + 1.0) * 0.5  
                    yaw_gatilho = lt - rt         
                    if abs(yaw_gatilho) > 0.1:
                        r_ref = yaw_gatilho

                if len(analog) >= 2 and abs(analog[1]) > 0.1:
                    az_joy = -analog[1]
                    thrust_ref = float(
                        (az_joy + 9.81) / max(np.cos(phi) * np.cos(theta), 0.5)
                    )

            # Saturação para o formato do Crazyflie (PWM + °/s)
            thrust_pwm = float(sat(thrust_ref * (pwm_max / a_max), 0.0, pwm_max))
            p_cmd = float(sat(p_ref, -rate_max, rate_max))
            q_cmd = float(sat(q_ref, -rate_max, rate_max))
            r_cmd = float(sat(r_ref, -psi_max, psi_max))
            thrust_aplicado = thrust_pwm * (a_max / pwm_max)

            if voo_real:
                _publicar_cmd(
                    ctx_ros,
                    thrust_pwm,
                    p_cmd,
                    q_cmd,
                    r_cmd,
                )
                a_real = X_2dot + np.array([0.0, 0.0, 9.81])
                thrust_exec = (X_2dot[2] + 9.81)/(np.cos(theta)*np.cos(phi))
            else:
                # ---------------- PLANTA DA SIMULAÇÃO OFFLINE ----------------
                if t >= idle_time and t_land < 2.0:
                    if controle == "linear":
                        phi = float(phi + p_cmd * dt)
                        theta = float(theta + q_cmd * dt)
                        psi = float((psi + r_cmd * dt + np.pi) % (2.0 * np.pi) - np.pi)
                        R = rotacao_zyx(phi, theta, psi)
                    else:
                        Kw = np.array(
                            [
                                [0.0, -r_cmd, q_cmd],
                                [r_cmd, 0.0, -p_cmd],
                                [-q_cmd, p_cmd, 0.0],
                            ]
                        )
                        R = R @ expm(Kw * dt)
                        phi, theta, psi = np.arctan2(R[2,1], R[2,2]), -np.arcsin(R[2,0]), np.arctan2(R[1,0], R[0,0])

                    X_2dot = np.array([0.0, 0.0, -9.81]) + R[:, 2] * thrust_aplicado
                    X_dot = X_dot + X_2dot * dt
                    X = X + X_dot * dt

                    if X[2] <= 0.0:
                        X[2] = 0.0
                        if X_dot[2] < 0.0:
                            X_dot[2] = 0.0
                        if X_2dot[2] < 0.0:
                            X_2dot[2] = 0.0
                else:
                    X_2dot = np.zeros(3)
                    X_dot = np.zeros(3)
                    if X[2] <= 0.0:
                        X[2] = 0.0
                        phi = 0.0
                        theta = 0.0
                        R = rotacao_zyx(phi, theta, psi)

                thrust_exec = thrust_aplicado

            # Registros para gráficos
            tempo.append(t)
            pd.append(Xd.copy())
            pr.append(X.copy())
            pveld.append(Xd_dot.copy())
            pvelr.append(X_dot.copy())
            paccd.append(Xd_2dot.copy())
            paccr.append(X_2dot.copy())
            pu.append([thrust_ref, p_ref, q_ref, r_ref])
            pu_drone.append(
                [thrust_pwm, np.rad2deg(p_cmd), np.rad2deg(q_cmd), np.rad2deg(r_cmd)]
            )
            patt.append([phi, theta, psi])
            ppsid.append(psid[0])
            ppsir.append(psi)
            pamax.append(a_max)
            pthrust.append(thrust_exec)

            # Animação 3D
            if ax is not None and (len(tempo) % 2 == 0):
                ax.cla()
                traj_arr = np.asarray(pr).T
                des_arr = np.asarray(pd).T
                ax.plot(des_arr[0], des_arr[1], des_arr[2], "b--", lw=1.0, alpha=0.7)
                ax.plot(traj_arr[0], traj_arr[1], traj_arr[2], "g-", lw=1.2)
                R_vis = rotacao_zyx(
                    escala_atitude * phi, escala_atitude * theta, psi
                )
                desenhar_quadrimotor(ax, X, R_vis, l_braco)
                ax.plot([Xd[0]], [Xd[1]], [Xd[2]], "b*")
                ax.set_xlim(-2.0, 2.0)
                ax.set_ylim(-2.0, 2.0)
                ax.set_zlim(0.0, 2.0)
                ax.set_box_aspect([1, 1, 0.5])
                ax.set_xlabel("x (m)")
                ax.set_ylabel("y (m)")
                ax.set_zlabel("z (m)")
                ax.set_title(
                    f"t = {t:4.1f} s | roll = {np.rad2deg(phi):+5.1f}°  "
                    f"pitch = {np.rad2deg(theta):+5.1f}°  "
                    f"yaw = {np.rad2deg(psi):+6.1f}°"
                )
                plt.pause(0.001)

            if t_land >= 2.0:
                break

    except KeyboardInterrupt:
        print("\nInterrompido pelo usuário.")
    finally:
        _finalizar_joystick(pygame_mod)
        if voo_real and ctx_ros is not None:
            _finalizar_voo_real(ctx_ros, cf)
        if fig is not None:
            plt.ioff()

    return {
        "tempo": np.asarray(tempo),
        "pd": np.asarray(pd).T if pd else np.zeros((3, 0)),
        "pr": np.asarray(pr).T if pr else np.zeros((3, 0)),
        "pveld": np.asarray(pveld).T if pveld else np.zeros((3, 0)),
        "pvelr": np.asarray(pvelr).T if pvelr else np.zeros((3, 0)),
        "paccd": np.asarray(paccd).T if paccd else np.zeros((3, 0)),
        "paccr": np.asarray(paccr).T if paccr else np.zeros((3, 0)),
        "pu": np.asarray(pu).T if pu else np.zeros((4, 0)),
        "pu_drone": np.asarray(pu_drone).T if pu_drone else np.zeros((4, 0)),
        "patt": np.asarray(patt).T if patt else np.zeros((3, 0)),
        "ppsid": np.asarray(ppsid),
        "ppsir": np.asarray(ppsir),
        "pamax": np.asarray(pamax),
        "pthrust": np.asarray(pthrust),
        "a_max": a_max,
        "pwm_max": pwm_max,
        "rate_max": rate_max,
    }


# =============================================================================
# PERSISTÊNCIA DE DADOS (CSV / NPZ)
# =============================================================================
COLUNAS_CSV = [
    "tempo",
    "xd", "yd", "zd",
    "x", "y", "z",
    "vxd", "vyd", "vzd",
    "vx", "vy", "vz",
    "axd", "ayd", "azd",
    "ax", "ay", "az",
    "phi", "theta", "psi",
    "psid", "psir",
    "thrust_ref", "p_ref", "q_ref", "r_ref",
    "thrust_pwm", "p_cmd_deg", "q_cmd_deg", "r_cmd_deg",
    "a_max", "thrust_exec",
]


def salvar_dados(resultados, destino, trajetoria="", controle="", voo_real=False):
    """Salva todos os dados plotados em CSV (padrão) ou NPZ."""
    tempo = resultados["tempo"]
    n = len(tempo)
    if n == 0:
        print("[DADOS] Sem amostras registradas para salvar.")
        return None

    if destino == "auto":
        modo = "real" if voo_real else "sim"
        carimbo = datetime.now().strftime("%Y%m%d_%H%M%S")
        nome_traj = trajetoria or "traj"
        nome_ctrl = controle or "ctrl"
        caminho = os.path.join("logs", f"{modo}_{nome_traj}_{nome_ctrl}_{carimbo}.csv")
    else:
        caminho = destino

    pasta = os.path.dirname(caminho)
    if pasta:
        os.makedirs(pasta, exist_ok=True)

    if caminho.lower().endswith(".npz"):
        np.savez(
            caminho,
            tempo=resultados["tempo"],
            pd=resultados["pd"],
            pr=resultados["pr"],
            pveld=resultados["pveld"],
            pvelr=resultados["pvelr"],
            paccd=resultados["paccd"],
            paccr=resultados["paccr"],
            pu=resultados["pu"],
            pu_drone=resultados["pu_drone"],
            patt=resultados["patt"],
            ppsid=resultados["ppsid"],
            ppsir=resultados["ppsir"],
            pamax=resultados["pamax"],
            pthrust=resultados["pthrust"],
            a_max=np.asarray(resultados.get("a_max", 20.0)),
            pwm_max=np.asarray(resultados.get("pwm_max", 60000)),
            rate_max=np.asarray(resultados.get("rate_max", np.deg2rad(300.0))),
        )
    else:
        pd = resultados["pd"]
        pr = resultados["pr"]
        pveld = resultados["pveld"]
        pvelr = resultados["pvelr"]
        paccd = resultados["paccd"]
        paccr = resultados["paccr"]
        patt = resultados["patt"]
        ppsid = resultados["ppsid"]
        ppsir = resultados["ppsir"]
        pu = resultados["pu"]
        pu_drone = resultados["pu_drone"]
        pamax = resultados["pamax"]
        pthrust = resultados["pthrust"]

        with open(caminho, "w", newline="", encoding="utf-8") as arq:
            writer = csv.writer(arq)
            writer.writerow(COLUNAS_CSV)
            for i in range(n):
                writer.writerow(
                    [
                        tempo[i],
                        pd[0, i], pd[1, i], pd[2, i],
                        pr[0, i], pr[1, i], pr[2, i],
                        pveld[0, i], pveld[1, i], pveld[2, i],
                        pvelr[0, i], pvelr[1, i], pvelr[2, i],
                        paccd[0, i], paccd[1, i], paccd[2, i],
                        paccr[0, i], paccr[1, i], paccr[2, i],
                        patt[0, i], patt[1, i], patt[2, i],
                        ppsid[i], ppsir[i],
                        pu[0, i], pu[1, i], pu[2, i], pu[3, i],
                        pu_drone[0, i], pu_drone[1, i], pu_drone[2, i], pu_drone[3, i],
                        pamax[i], pthrust[i],
                    ]
                )

    print(f"[DADOS] Salvas {n} amostras em: {caminho}")
    return caminho


def carregar_dados(caminho):
    """Recarrega um arquivo .csv ou .npz salvo anteriormente para uso em plotar()."""
    if not os.path.exists(caminho):
        raise RuntimeError(f"Arquivo de dados não encontrado: {caminho}")

    if caminho.lower().endswith(".npz"):
        with np.load(caminho) as d:
            return {
                "tempo": np.asarray(d["tempo"]),
                "pd": np.asarray(d["pd"]),
                "pr": np.asarray(d["pr"]),
                "pveld": np.asarray(d["pveld"]),
                "pvelr": np.asarray(d["pvelr"]),
                "paccd": np.asarray(d["paccd"]),
                "paccr": np.asarray(d["paccr"]),
                "pu": np.asarray(d["pu"]),
                "pu_drone": np.asarray(d["pu_drone"]),
                "patt": np.asarray(d["patt"]),
                "ppsid": np.asarray(d["ppsid"]),
                "ppsir": np.asarray(d["ppsir"]),
                "pamax": np.asarray(d["pamax"]),
                "pthrust": np.asarray(d["pthrust"]),
                "a_max": float(d["a_max"]) if "a_max" in d else 20.0,
                "pwm_max": int(d["pwm_max"]) if "pwm_max" in d else 60000,
                "rate_max": float(d["rate_max"]) if "rate_max" in d else float(np.deg2rad(300.0)),
            }

    colunas = {nome: [] for nome in COLUNAS_CSV}
    with open(caminho, "r", newline="", encoding="utf-8") as arq:
        reader = csv.DictReader(arq)
        for linha in reader:
            for nome in COLUNAS_CSV:
                colunas[nome].append(float(linha[nome]))

    def _arr(nome):
        return np.asarray(colunas[nome], dtype=float)

    def _mat(*nomes):
        if not colunas[nomes[0]]:
            return np.zeros((len(nomes), 0), dtype=float)
        return np.vstack([_arr(n) for n in nomes])

    pamax = _arr("a_max")
    return {
        "tempo": _arr("tempo"),
        "pd": _mat("xd", "yd", "zd"),
        "pr": _mat("x", "y", "z"),
        "pveld": _mat("vxd", "vyd", "vzd"),
        "pvelr": _mat("vx", "vy", "vz"),
        "paccd": _mat("axd", "ayd", "azd"),
        "paccr": _mat("ax", "ay", "az"),
        "pu": _mat("thrust_ref", "p_ref", "q_ref", "r_ref"),
        "pu_drone": _mat("thrust_pwm", "p_cmd_deg", "q_cmd_deg", "r_cmd_deg"),
        "patt": _mat("phi", "theta", "psi"),
        "ppsid": _arr("psid"),
        "ppsir": _arr("psir"),
        "pamax": pamax,
        "pthrust": _arr("thrust_exec"),
        "a_max": float(pamax[-1]) if len(pamax) > 0 else 20.0,
        "pwm_max": 60000,
        "rate_max": float(np.deg2rad(300.0)),
    }


# =============================================================================
# GRÁFICOS
# =============================================================================
def plotar(r):
    """Gera os 9 gráficos de desempenho e análise de controle."""
    tempo = r["tempo"]
    if len(tempo) == 0:
        print("Sem amostras registradas para plotar.")
        return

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

    er = pd - pr
    err = (ppsid - ppsir + np.pi) % (2 * np.pi) - np.pi
    d_xy = np.sqrt(er[0] ** 2 + er[1] ** 2)
    d_3d = np.linalg.norm(er, axis=0)
    print(f"Erro euclidiano xy: médio = {d_xy.mean():.4f} m, máximo = {d_xy.max():.4f} m")
    print(f"Erro euclidiano 3D: médio = {d_3d.mean():.4f} m, máximo = {d_3d.max():.4f} m")
    if pu_drone is not None and pu_drone.size > 0:
        max_rate_deg = np.max(np.abs(pu_drone[1:4]))
        print(
            f"Pico de comando: PWM = {int(pu_drone[0].max())} / {pwm_max} "
            f"(T_ref = {pu[0].max():.2f} / {a_max:.2f} m/s²) | "
            f"|rate| máx = {max_rate_deg:.1f} / {np.rad2deg(rate_max):.0f} °/s"
        )

    # 1. Trajetória 3D
    fig = plt.figure("Trajetória 3D", figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(pd[0], pd[1], pd[2], "b--", lw=1.2, label="Desejada")
    ax.plot(pr[0], pr[1], pr[2], "g", lw=1.2, label="Realizada")
    ax.plot([pr[0, 0]], [pr[1, 0]], [pr[2, 0]], "go", markersize=6, label="Início")
    ax.plot([pr[0, -1]], [pr[1, -1]], [pr[2, -1]], "rs", markersize=6, label="Fim")
    ax.set_xlim(-2, 2)
    ax.set_ylim(-2, 2)
    ax.set_zlim(0, 2)
    ax.set_box_aspect([1, 1, 0.5])
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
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
    if patt is not None and patt.size > 0:
        fig, axs = plt.subplots(3, 1, num="Atitude vs. Tempo", sharex=True, figsize=(9, 6))
        axs[0].plot(tempo, np.rad2deg(patt[0]), "r", lw=1.2, label="Rolagem realizada (φ)")
        axs[0].set_ylabel("Rolagem φ (°)")
        axs[0].legend(loc="upper right")
        axs[0].grid(True)

        axs[1].plot(tempo, np.rad2deg(patt[1]), "r", lw=1.2, label="Arfagem realizada (θ)")
        axs[1].set_ylabel("Arfagem θ (°)")
        axs[1].legend(loc="upper right")
        axs[1].grid(True)

        axs[2].plot(tempo, np.rad2deg(patt[2]), "r", lw=1.2, label="Guinada realizada (ψ)")
        axs[2].plot(tempo, np.rad2deg(ppsid), "b--", lw=1.2, label="Guinada desejada (ψ_d)")
        axs[2].set_ylabel("Guinada ψ (°)")
        axs[2].legend(loc="upper right")
        axs[2].grid(True)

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
        functions=(lambda val: val * ganho_pwm, lambda val: val / ganho_pwm),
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
    parser = argparse.ArgumentParser(
        description="Simulação offline (padrão) ou voo real via ROS (--sem-animacao) do Crazyflie"
    )
    parser.add_argument(
        "--trajetoria",
        default="lemniscata",
        choices=["lemniscata", "waypoints", "hover", "pringles"],
        help="Tipo de trajetória desejada",
    )
    parser.add_argument(
        "--controle",
        default="icuas",
        choices=["linear", "icuas"],
        help="Lei de controle utilizada",
    )
    parser.add_argument(
        "--sem-animacao",
        action="store_true",
        help="Desativa a animação 3D e troca automaticamente para voo real via ROS",
    )
    parser.add_argument(
        "--escala-atitude",
        type=float,
        default=1.0,
        help="Fator visual para ampliar pitch/roll na animação (padrão: 1.0)",
    )
    parser.add_argument(
        "--a-max",
        type=float,
        default=None,
        help="Aceleração específica máxima (m/s²) correspondente a 60k PWM",
    )
    parser.add_argument(
        "--duracao",
        type=float,
        default=None,
        help="Duração máxima em segundos (padrão: 60s em simulação, 900s em voo real)",
    )
    parser.add_argument(
        "--cf",
        default="cf1",
        help="Namespace do Crazyflie no ROS/OptiTrack em modo de voo real (padrão: cf1)",
    )
    parser.add_argument(
        "--tilt-max", 
        type=float, 
        default=5.0,
        help="Inclinação máxima do drone desejada (Para calculo de X_2dot)")
    parser.add_argument(
        "--salvar",
        nargs="?",
        const="auto",
        default=None,
        metavar="CAMINHO",
        help="Salva todos os dados plotados em CSV (ou NPZ). Sem caminho, salva automaticamente em logs/",
    )
    parser.add_argument(
        "--carregar",
        default=None,
        metavar="ARQUIVO",
        help="Carrega um arquivo .csv ou .npz salvo anteriormente e plota os gráficos sem simular",
    )
    args = parser.parse_args()

    try:
        if args.carregar is not None:
            resultados = carregar_dados(args.carregar)
        else:
            resultados = simular(
                trajetoria=args.trajetoria,
                controle=args.controle,
                animar=not args.sem_animacao,
                escala_atitude=args.escala_atitude,
                a_max_inicial=args.a_max,
                duracao=args.duracao,
                cf=args.cf,
                tilt_max=args.tilt_max,
            )
            if args.salvar is not None:
                salvar_dados(
                    resultados,
                    args.salvar,
                    trajetoria=args.trajetoria,
                    controle=args.controle,
                    voo_real=args.sem_animacao,
                )
    except RuntimeError as erro:
        print(f"Erro: {erro}", file=sys.stderr)
        sys.exit(1)

    plotar(resultados)
