# Controle Crazyflie com ROS Noetic e OptiTrack

Script Python ([`crazyflie_indi_simulation.py`](crazyflie_indi_simulation.py)) para controle em tempo real de um Crazyflie via **ROS Noetic**, usando leitura de pose do **OptiTrack** (`/natnet_ros/cf1/pose`), joystick via `pygame` e visualização/gráficos com `matplotlib`.

---

## Arquivos do repositório

- `crazyflie_indi_simulation.py` — código principal de controle, leitura de sensores/joystick e plotagem dos resultados.
- `Dockerfile` — imagem baseada em `ros:noetic-ros-base` com `rospy`, `std_msgs`, `std_srvs`, `geometry_msgs`, `python3-tk`, `numpy`, `scipy`, `matplotlib` e `pygame`.
- `docker_noetic.sh` — script auxiliar para construir e abrir o container conectado à rede ROS, tela gráfica (X11) e joystick (`/dev/input`).
- `.dockerignore` — evita enviar pastas locais (`.venv/`, `.git/`, etc.) durante o build do Docker.
- `requirements.txt` — dependências Python (para uso fora do Docker, em máquina já com ROS Noetic nativo).

---

## Pré-requisitos

### No servidor ROS (ex.: `192.168.0.100`)
- `roscore` rodando na porta `11311`.
- Driver do Crazyflie ativo com os tópicos/serviços:
  - `/cf1/arm` (`std_srvs/SetBool`)
  - `/cf1/cmd_vel` (`geometry_msgs/Twist`)
  - `/cf1/crazyflieIsFlying` (`std_msgs/Bool`)
- NatNet/OptiTrack publicando:
  - `/natnet_ros/cf1/pose` (`geometry_msgs/PoseStamped`)

### Neste computador (Ubuntu 22.04)
- Conectado na mesma sub-rede do servidor ROS (`192.168.0.x`, preferencialmente via cabo Ethernet).
- **Joystick USB conectado** (o script lê o controle `0` via `pygame.joystick.Joystick(0)`).
- **Docker** instalado (recomendado no Ubuntu 22.04, que não possui pacotes nativos do ROS Noetic via `apt`).

---

## Guia rápido (com Docker — Ubuntu 22.04)

### 1. Instalar o Docker (apenas uma vez)
```bash
sudo apt update && sudo apt install -y docker.io
sudo usermod -aG docker $USER && newgrp docker
```

### 2. Clonar e entrar na pasta
```bash
git clone git@github.com:PunkyBuddha/Controle-e-Modelagem-de-Quadmotores.git
cd Controle-e-Modelagem-de-Quadmotores
```

### 3. Abrir o container ROS Noetic
Na primeira vez, o script constrói a imagem `quadrotor-noetic` automaticamente:
```bash
./docker_noetic.sh
```
*(Se o mestre ROS estiver em outro IP que não `192.168.0.100`, exporte antes: `ROS_MASTER_URI=http://SEU_IP:11311 ./docker_noetic.sh`.)*

### 4. Testar a conexão e rodar o código
Já dentro do container (`root@...:/workspace#`):
```bash
rostopic list
python3 crazyflie_indi_simulation.py --sem-animacao
```

Opções disponíveis:
```bash
python3 crazyflie_indi_simulation.py \
  --trajetoria lemniscata \   # lemniscata | waypoints | posicionamento
  --controle icuas \          # icuas | linear
  --sem-animacao              # recomendado no voo real (evita atrasar o loop com gráfico 3D)
```

Para sair do container ao terminar, digite `exit`.

---

## Alternativa sem Docker (em PC já com ROS Noetic nativo / Ubuntu 20.04)

```bash
sudo apt install -y python3-tk ros-noetic-std-msgs ros-noetic-std-srvs ros-noetic-geometry-msgs
pip3 install -r requirements.txt

source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://192.168.0.100:11311
export ROS_IP=$(hostname -I | awk '{print $1}')

python3 crazyflie_indi_simulation.py --sem-animacao
```

---

## Problemas comuns

- **`permission denied` no `/var/run/docker.sock`:** rode `newgrp docker` no terminal (ou faça logout/login no Ubuntu após instalar o Docker).
- **`pygame.error: Invalid joystick device number`:** conecte o joystick USB. Se plugou depois de abrir o container, saia (`exit`) e entre de novo com `./docker_noetic.sh`.
- **Reconstruir a imagem após alterar o `Dockerfile`:** `./docker_noetic.sh --build`.
- **Parar o experimento com segurança:** pressione `Ctrl+C` (envia comandos zerados no `/cf1/cmd_vel` antes de encerrar) ou aperte o botão `0` (A) do joystick para iniciar o pouso.
