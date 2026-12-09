# LORA: robô diferencial com SLAM e navegação autônoma (ROS 2)

O LORA é um robô de duas rodas com um LiDAR LD14P. Ele mapeia o ambiente com o **Cartographer** e
navega até um ponto com o **Nav2**. O processamento é dividido em duas partes:

- **Raspberry Pi** (no robô): roda `pi/server_robo.py`, que aciona os motores, lê os encoders e
  repassa os dados do LiDAR pela rede.
- **Notebook** (ROS 2 Humble): roda o pacote `lora_robot` com o driver do LiDAR, a odometria, o
  SLAM e a navegação.


## Estrutura

| Caminho | O que é |
|---|---|
| `pi/server_robo.py` | Servidor do Pi: motores, encoders e túnel do LiDAR |
| `src/lora_robot/` | Pacote ROS 2 do robô |
| `src/lora_robot/lora_robot/` | Nós: `bridge_node` (comando e odometria), `filtro_node` (scan de 180°), `teleop_node` (teclado) |
| `src/lora_robot/launch/` | `bringup`, `cartographer` e `navegacao` |
| `src/lora_robot/config/` | Cartographer (`lora_2d.lua`), Nav2 (`nav2_params.yaml`) e RViz2 |
| `src/ldlidar_sl_ros2/` | Driver do LiDAR LD14P, da LDROBOT, com 3 ajustes (ver [Driver do LiDAR](#driver-do-lidar)) |
| `mapa_corredor.*` | Mapa salvo de exemplo, usado pelo modo `localizacao` |

## Requisitos

**Notebook:** Ubuntu 22.04 com ROS 2 Humble e:
```bash
sudo apt install ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup socat
```

**Raspberry Pi:** Python 3 com `RPi.GPIO` e `socat` (`sudo apt install socat`). O LiDAR fica em
`/dev/ttyUSB0`.

**Hardware:** ponte H L298N, dois motores DC com encoder óptico de 1 canal (disco de 20 furos) e
LiDAR LD14P. A pinagem está no topo do `server_robo.py`.

O notebook e o Pi precisam estar na mesma rede.

## Instalação

```bash
git clone https://github.com/GabrielLuzziC/LORA.git lora_ws
cd lora_ws
colcon build
source install/setup.bash
```

Copie o servidor para o Pi:
```bash
scp pi/server_robo.py <usuario>@<ip do Pi>:~/
```

## Como rodar

### 1. Pi: subir o servidor

```bash
python3 ~/server_robo.py
```
Deve aparecer `Túnel LiDAR ativo: /dev/ttyUSB0 (230400 bps) -> TCP 8888`. Deixe esse terminal aberto.

Em todos os comandos abaixo, troque `<ip do Pi>` pelo IP do Pi na sua rede. Em cada terminal novo
do notebook, rode antes `source ~/lora_ws/install/setup.bash`.

### 2. Só dirigir (teste do robô)

```bash
ros2 launch lora_robot bringup.launch.py pi_ip:=<ip do Pi>
ros2 run lora_robot teleop_node        # outro terminal
```

| Tecla | Ação |
|---|---|
| `W` / `S` | frente / ré |
| `A` / `D` | gira no lugar para a esquerda / direita |
| espaço | para |
| `q` | sai |

O robô para sozinho ao soltar a tecla.

### 3. Fazer um mapa (Cartographer)

```bash
ros2 launch lora_robot cartographer.launch.py pi_ip:=<ip do Pi>
ros2 run lora_robot teleop_node        # outro terminal
```
A pose em que o robô está ao subir o launch vira a origem do mapa. Comece a pelo menos 30 cm das
paredes. Prefira retas, gire em toques curtos e espere ~1 s parado depois de cada giro.

**Salve o mapa antes de fechar o launch** (fechar antes perde o mapa):
```bash
ros2 run nav2_map_server map_saver_cli -f ~/lora_ws/meu_mapa --ros-args -p map_subscribe_transient_local:=false
```

### 4. Navegar até um ponto (Nav2)

Dois modos. Use só um por vez:

| Modo | Mapa | Comando |
|---|---|---|
| `slam` | feito ao vivo pelo Cartographer | `ros2 launch lora_robot navegacao.launch.py modo:=slam pi_ip:=<ip do Pi>` |
| `localizacao` | mapa salvo + AMCL | `ros2 launch lora_robot navegacao.launch.py modo:=localizacao pi_ip:=<ip do Pi> map:=$HOME/lora_ws/meu_mapa.yaml` |

No modo `localizacao`, o AMCL assume que o robô está na origem do mapa, ou seja, no ponto e na
direção em que ele estava quando o mapa começou a ser feito. Se ele estiver em outro lugar,
indique a pose no RViz2 com **2D Pose Estimate** antes do primeiro destino.

Para mandar um destino, use o botão **Nav2 Goal** no RViz2 ou a linha de comando (x e y em metros,
no referencial do mapa):
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.0}, orientation: {w: 1.0}}}}"
```
O robô para a até 10 cm do destino; a orientação final é ignorada. Feche o `teleop_node` antes,
porque ele também publica em `/cmd_vel`. Para interromper, use só **Cancel** no RViz2.

### 5. RViz2 à parte

Se o RViz2 travar, o SLAM e o Nav2 continuam rodando. Para não depender dele, suba o launch com
`use_rviz:=false` e abra o RViz2 em outro terminal (de preferência fora do VS Code). Ele pode ser
fechado e reaberto sem derrubar o resto.

Mapeamento (`cartographer.launch.py`):
```bash
rviz2 -d $(ros2 pkg prefix lora_robot)/share/lora_robot/config/lora_slam.rviz
```

Navegação (`navegacao.launch.py`):
```bash
rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz
```

## Argumentos dos launches

| Argumento | Padrão | Launches | Descrição |
|---|---|---|---|
| `pi_ip` | `192.168.1.23` | todos | IP do Raspberry Pi |
| `auto_socat` | `true` | bringup, cartographer | Abre o túnel do LiDAR se `/tmp/ttyLiDAR` não existir |
| `use_rviz` | `true` | cartographer, navegacao | Abre o RViz2 |
| `scan_topic` | `/scan_front` | cartographer | Scan usado pelo Cartographer |
| `resolution` | `0.03` | cartographer | Tamanho da célula do mapa (m) |
| `map_publish_period` | `0.5` | cartographer | Período de publicação do `/map` (s) |
| `modo` | `slam` | navegacao | `slam` ou `localizacao` |
| `map` | `~/lora_ws/mapa_corredor.yaml` | navegacao | Mapa do modo `localizacao` |
| `atraso_nav2` | `6.0` | navegacao | Segundos de espera antes de subir o Nav2 |

## Tópicos e TF

| Nome | Publicado por |
|---|---|
| `/scan`, `/scan_front` | `ldlidar_sl_ros2`, `filtro_node` |
| `/odom`, TF `odom -> base_link` | `bridge_node` |
| `/map`, TF `map -> odom` | Cartographer (modo `slam`) ou map_server + AMCL (modo `localizacao`) |
| `/cmd_vel` | `teleop_node` ou Nav2 |

Zerar a odometria: `ros2 service call /reset_odom std_srvs/srv/Empty`.

## Driver do LiDAR

O driver em `src/ldlidar_sl_ros2/` é uma cópia do repositório oficial da LDROBOT, sob licença MIT:
[ldrobotSensorTeam/ldlidar_sl_ros2](https://github.com/ldrobotSensorTeam/ldlidar_sl_ros2)
(commit [`d70802a`](https://github.com/ldrobotSensorTeam/ldlidar_sl_ros2/commit/d70802ac5d46e4e02c8318b2769f508f0f86172e)).

Diferenças em relação ao original:

| Arquivo | Mudança | Motivo |
|---|---|---|
| `launch/ld14p.launch.py` | `port_name`: `/dev/ttyUSB0` → `/tmp/ttyLiDAR` | O LiDAR fica no Pi e chega ao notebook pelo túnel `socat` |
| `launch/ld14p.launch.py` | TF `base_link -> base_laser`: `0 0 0.18 0 0 0` → `0.18 0 0.18 3.1416 0 0` | Posição do LiDAR no LORA: 18 cm à frente do eixo e girado 180° |
| `ldlidar_driver/src/log_module.cpp` | `#include <pthread.h>` | Corrige a compilação no Ubuntu 22.04 |
