#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plota os resultados gerados pela versão C++ (crazyflie_indi_simulation.cpp),
reaproveitando as mesmas funções de gráfico da versão Python.

Uso:
    python3 plotar_csv.py [resultados_cpp.csv]
"""

import os
import sys

# Se executado com outro interpretador (ex.: /bin/python3), reexecuta com o
# Python do .venv do projeto (antes de importar numpy/matplotlib).
_VENV = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".venv")
_VENV_PY = os.path.join(_VENV, "bin", "python")
if (__name__ == "__main__" and os.path.exists(_VENV_PY)
        and os.path.realpath(sys.prefix) != os.path.realpath(_VENV)
        and not os.environ.get("CRAZYFLIE_SEM_REEXEC")):
    os.environ["CRAZYFLIE_SEM_REEXEC"] = "1"
    os.execv(_VENV_PY, [_VENV_PY] + sys.argv)

import numpy as np  # noqa: E402

from crazyflie_indi_simulation import plotar  # noqa: E402


def carregar_csv(caminho):
    d = np.genfromtxt(caminho, delimiter=",", names=True)
    col = lambda *nomes: np.vstack([d[n] for n in nomes])
    return dict(
        tempo=d["tempo"],
        pd=col("xd", "yd", "zd"), pr=col("x", "y", "z"),
        pveld=col("vxd", "vyd", "vzd"), pvelr=col("vx", "vy", "vz"),
        paccd=col("axd", "ayd", "azd"), paccr=col("ax", "ay", "az"),
        pu=col("u_theta", "u_phi", "u_z", "u_psi"),
        pibks=col("ui_theta", "ui_phi", "ui_z", "ui_psi"),
        ppsid=d["psid"], ppsir=d["psi"],
    )


if __name__ == "__main__":
    arquivo = sys.argv[1] if len(sys.argv) > 1 else "resultados_cpp.csv"
    plotar(carregar_csv(arquivo))

