#!/bin/bash
# Abre a prova completa para a apresentação: dois terminais, um com a arena e outro com a
# solução (robô, localização, Nav2, desvio dos obstáculos e a árvore).
#
# Uso: ./apresentacao.sh [--oficial] [--sem-gazebo] [--sem-rviz]
#   (sem opções)   arena com a configuração da avaliação (perfil arena_tarefa.yaml: sorteio,
#                  obstáculos móveis, evento dinâmico e plano da equipe), sem editar o
#                  challenge.yaml do professor, com as janelas do Gazebo e do RViz
#   --oficial      arena.launch.py do professor, com o challenge.yaml dele, como na avaliação
#   --sem-gazebo   Gazebo sem janela (mais leve: bom para gravar só o RViz)
#   --sem-rviz     solução sem o RViz
#
# O workspace é ~/ros2_ws; para outro, use WS=/caminho ./apresentacao.sh
# Para fechar: Ctrl+C no terminal da solução e depois no da arena (nunca Ctrl+Z).

WS=${WS:-$HOME/ros2_ws}
OFICIAL=0
HEADLESS=false
RVIZ=true

for opcao in "$@"; do
  case $opcao in
    --oficial) OFICIAL=1 ;;
    --sem-gazebo) HEADLESS=true ;;
    --sem-rviz) RVIZ=false ;;
    -h|--help) sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Opção desconhecida: $opcao (veja ./apresentacao.sh --help)"; exit 1 ;;
  esac
done

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "Não achei $WS/install/setup.bash: compile o workspace antes (README, 'Como compilar')."
  exit 1
fi
# A solução fecha mal com um Gazebo de outra execução aberto (mesmo nome de robô).
if pgrep -x gzserver > /dev/null; then
  echo "Já há um Gazebo aberto. Feche-o antes (Ctrl+C no terminal dele, ou: pkill -x gzserver)."
  exit 1
fi

# Ambiente de cada terminal: ROS, workspace e Gazebo.
AMBIENTE="cd '$WS' && source /opt/ros/humble/setup.bash && source install/setup.bash \
&& source /usr/share/gazebo/setup.bash"

# O headless sobrescreve o YAML: só é passado se pedido (--sem-gazebo).
if [ $OFICIAL = 1 ]; then
  ARENA="ros2 launch warehouse_task_challenge arena.launch.py"
else
  ARENA="ros2 launch projeto_final arena_teste.launch.py perfil:=arena_tarefa.yaml"
fi
[ $HEADLESS = true ] && ARENA="$ARENA headless:=true"

# A solução espera a arena ficar pronta (o serviço de início da prova aparecer).
ESPERA="echo 'Esperando a arena (/challenge04/start) ...'; \
until ros2 service list 2>/dev/null | grep -q /challenge04/start; do sleep 2; done; sleep 5"
SOLUCAO="ros2 launch projeto_final solucao.launch.py rviz:=$RVIZ groot:=false"

# exec bash: o terminal continua aberto no fim, com o placar na tela.
gnome-terminal --title="1 - Arena" -- bash -c "$AMBIENTE && echo '\$ $ARENA' && $ARENA; exec bash"
sleep 2
gnome-terminal --title="2 - Solução" -- bash -c "$AMBIENTE && $ESPERA && echo '\$ $SOLUCAO' \
&& $SOLUCAO; exec bash"

echo "Abertos: '1 - Arena' e '2 - Solução'. O placar aparece no terminal da solução."
