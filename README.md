# Controle de Quadrimotores — Crazyflie (Simulação Offline e Voo Real)

Este repositório reúne o controlador unificado [`crazyflie_controle.py`](crazyflie_controle.py) para **simulação offline** e **voo real via ROS Noetic + OptiTrack**, além do ambiente Docker e lista de dependências Python.

---

## Arquivos do Repositório

- **`crazyflie_controle.py`**: Script único com troca automática de modo pela flag `--sem-animacao`:
  - **Padrão (com animação)**: executa **simulação offline** completa (não depende de ROS, OptiTrack ou joystick), com animação 3D em tempo real e geração de 9 gráficos de desempenho.
  - **Com `--sem-animacao`**: troca para **voo real via ROS Noetic**, conectando aos tópicos `/natnet_ros/<cf>/pose`, `/<cf>/crazyflieIsFlying`, `/<cf>/cmd_vel`, ao serviço `/<cf>/arm` e ao joystick (quando conectado).
- **`Dockerfile` / `docker_noetic.sh`**: Ambiente containerizado com ROS Noetic (`std_msgs`, `geometry_msgs`) e bibliotecas Python configuradas para o voo real.
- **`requirements.txt`**: Dependências Python para rodar a simulação offline fora do Docker.
- **`logs/`**: Pasta destino padrão para salvar os arquivos de telemetria (`--salvar`).

---

## Como Instalar e Executar

### 1. Simulação Offline (fora do Docker)

Pré-requisito de sistema (para janela gráfica com TkAgg no Ubuntu/Debian):

```bash
sudo apt update && sudo apt install -y python3-venv python3-tk
```

Crie o ambiente virtual e instale as dependências Python:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Rode a simulação padrão (abre a animação 3D e os 9 gráficos ao final):

```bash
python3 crazyflie_controle.py
```

Exemplos úteis:

```bash
# Controlador linear em trajetória por waypoints por 45 segundos
python3 crazyflie_controle.py --controle linear --trajetoria waypoints --duracao 45

# Salvar todos os dados plotados em CSV automático (logs/) e reexibir depois
python3 crazyflie_controle.py --salvar
python3 crazyflie_controle.py --carregar logs/sim_lemniscata_icuas_20261203_142515.csv

# Simulação em ambiente headless (sem abrir janela gráfica durante testes)
MPLBACKEND=Agg python3 crazyflie_controle.py --duracao 20
```

> **Atenção:** a flag `--sem-animacao` **não** significa "simulação sem janela"; ela ativa o modo de **voo real via ROS**. Para simular offline sem interface gráfica, utilize `MPLBACKEND=Agg`.

---

### 2. Voo Real com Crazyflie (`--sem-animacao` no ROS Noetic)

Construa a imagem Docker na primeira vez (ou sempre que alterar o `Dockerfile`; o `docker_noetic.sh` também constrói automaticamente se ela ainda não existir):

```bash
docker build -t quadrotor-noetic .
```

Por padrão, o `docker_noetic.sh` configura `ROS_MASTER_URI=http://192.168.0.100:11311` e detecta o `ROS_IP` na faixa `192.168.0.*`. Caso utilize outro endereço de mestre ROS, exporte antes de executar:

```bash
export ROS_MASTER_URI=http://<IP_DO_MESTRE>:11311
export ROS_IP=<SEU_IP_LOCAL>
```

Execute o voo real usando `--sem-animacao` dentro do container ROS Noetic:

```bash
./docker_noetic.sh python3 crazyflie_controle.py --sem-animacao
```

Para selecionar outro namespace de Crazyflie (padrão `cf1`) ou outra trajetória:

```bash
./docker_noetic.sh python3 crazyflie_controle.py --sem-animacao --cf cf2 --trajetoria hover
```

Tópicos e serviços utilizados no modo real (`--cf <cf>`):
- **Assinaturas:** `/natnet_ros/<cf>/pose` (`geometry_msgs/PoseStamped`) e `/<cf>/crazyflieIsFlying` (`std_msgs/Bool`)
- **Publicação:** `/<cf>/cmd_vel` (`geometry_msgs/Twist`)
- **Serviço:** `/<cf>/arm` (`std_srvs/SetBool`)

---

## Parâmetros da CLI (`crazyflie_controle.py`)

| Flag | Valores | Padrão | Descrição |
| --- | --- | --- | --- |
| `--trajetoria` | `lemniscata`, `waypoints`, `hover`, `pringles` | `lemniscata` | Trajetória de referência |
| `--controle` | `icuas`, `linear` | `icuas` | Lei de controle |
| `--sem-animacao` | flag | desativado | Troca de simulação offline para voo real via ROS |
| `--duracao` | float (s) | `60.0` (sim) / `900.0` (real) | Tempo máximo de execução |
| `--escala-atitude` | float | `1.0` | Ampliação visual de pitch/roll na animação 3D |
| `--a-max` | float (m/s²) | adaptativo (`20.0`) | Aceleração correspondente a 60k PWM |
| `--tilt-max` | float (°) | `5.0` | Inclinação máxima desejada (entre 5° e 60°) usada no cálculo de frequência/aceleração da trajetória |
| `--cf` | string | `cf1` | Namespace do drone no ROS/OptiTrack (modo real) |
| `--salvar` | caminho opcional | desativado | Salva os 34 sinais plotados em `.csv` ou `.npz` (sem argumento, grava em `logs/`) |
| `--carregar` | caminho | desativado | Carrega um `.csv` ou `.npz` salvo anteriormente e exibe os 9 gráficos sem simular |

---

## Controle via Joystick (Simulação e Voo Real)

Quando um controle (ex.: Xbox) está conectado via USB/Bluetooth, ele atua automaticamente nos dois modos (com fallback seguro se nenhum controle for detectado):

- **Botão `A` (`digital[0]`)**: solicita pouso (desativa modo manual).
- **Botão `B` (`digital[1]`)**: corte imediato de emergência.
- **Botão `X` (`digital[2]`)**: centraliza em `hover` (reativa modo automático).
- **Botão `Y` (`digital[3]`)**: alterna (**toggle**) entre modo **AUTO** e modo **MANUAL** (desativa o controlador automático e deixa apenas o joystick).
- **Analógico direito (`analog[3]`, `analog[4]`)**: roll (`p_ref`) e pitch (`q_ref`).
- **Analógico esquerdo vertical (`analog[1]`)**: aceleração vertical / empuxo (`thrust_ref`).
- **Gatilhos `LT` / `RT` (`analog[2]`, `analog[5]`)**: guinada (`r_ref`).
