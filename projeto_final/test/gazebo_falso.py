# Gazebo de mentira para os testes das issues 06 e 07 (sem simulador).
#
# Publica /gazebo/model_states com o robô e atende /gazebo/set_entity_state
# (teleporte), que é tudo o que o avaliador do professor e o nosso teleporte usam
# do Gazebo. Também sobe o avaliador do professor no mesmo processo, com os
# parâmetros que o arena.launch.py passaria a ele.

from pathlib import Path
import threading
import time

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node

RAIZ = Path(__file__).resolve().parents[1]
MAPA = str(RAIZ / 'maps' / 'galpao_nav.yaml')


class GazeboFalso(Node):

    # "atraso" é quanto o teleporte demora (s): simula o tempo de ir à estação.
    # "falhas": quantos teleportes seguidos, a partir do "falhar_no"-ésimo, o Gazebo
    # recusa (simula o Nav2 desistindo). "deslocar_no": esse teleporte põe o robô
    # 0,8 m ao lado do pedido (simula o "chegou" falso do Nav2).
    def __init__(self, robot_name='my_robot', atraso=0.0, falhas=0, falhar_no=1,
                 deslocar_no=0):
        super().__init__('gazebo_falso')
        self.robot_name = robot_name
        self.atraso = atraso
        self.falhas, self.falhar_no, self.deslocar_no = falhas, falhar_no, deslocar_no
        self.pedidos = 0
        # ao_mover(x, y): chamado a cada pedido de teleporte, antes de o robô se mover
        # (o robô "está a caminho" enquanto ele roda). Usado pelo teste da issue 08.
        self.ao_mover = None
        self.xy = (0.0, 0.0)
        self.movimentos = []
        self.trava = threading.Lock()
        self.pub = self.create_publisher(ModelStates, '/gazebo/model_states', 10)
        self.create_service(SetEntityState, '/gazebo/set_entity_state', self._mover)
        self.create_timer(0.02, self._publicar)

    def _mover(self, pedido, resposta):
        if self.atraso:
            time.sleep(self.atraso)
        p = pedido.state.pose.position
        if self.ao_mover is not None:
            self.ao_mover(p.x, p.y)
        self.pedidos += 1
        if self.falhar_no <= self.pedidos < self.falhar_no + self.falhas:
            resposta.success = False
            return resposta
        with self.trava:
            self.xy = (p.x + (0.8 if self.pedidos == self.deslocar_no else 0.0), p.y)
            self.movimentos.append(self.xy)
        resposta.success = True
        return resposta

    def _publicar(self):
        msg = ModelStates()
        msg.name = ['ground_plane', self.robot_name]
        pose = Pose()
        with self.trava:
            pose.position.x, pose.position.y = self.xy
        pose.position.z = 0.05
        msg.pose = [Pose(), pose]
        msg.twist = [Twist(), Twist()]
        self.pub.publish(msg)


# Argumentos de linha de comando do ROS para o avaliador (os mesmos nomes do
# arena.launch.py). Valem para todos os nós do processo; os nossos ignoram os que
# não declaram.
def argumentos_avaliador(plano_da_equipe=True, evento=True, atraso_evento=1.0,
                         sortear=False, semente=7, tempo_max=120.0):
    from ament_index_python.packages import get_package_share_directory
    config = Path(get_package_share_directory('warehouse_task_challenge')) / 'config'
    parametros = {
        'robot_name': 'my_robot', 'arrival_tolerance': 0.65, 'max_time_sec': tempo_max,
        'dynamic_event_delay_sec': atraso_evento,
        'dynamic_event_enabled': evento, 'stations_file': str(config / 'stations.json'),
        'mission_file': str(config / 'mission.json'), 'randomize_mission': sortear,
        'random_seed': semente, 'position_jitter_m': 0.25, 'verbose': False,
        'visual_debug': False, 'require_plan_submission': plano_da_equipe,
        'mapa': MAPA, 'navegacao': 'teleporte',
    }
    args = ['--ros-args']
    for chave, valor in parametros.items():
        texto = str(valor).lower() if isinstance(valor, bool) else str(valor)
        args += ['-p', f'{chave}:={texto}']
    return args


# Dispara o evento dinâmico do avaliador no meio da primeira ida a "estacao" (issue
# 08): quando chega o pedido de teleporte para lá, zera o atraso do evento (o tick
# do avaliador o dispara), espera ele sair e só então deixa o robô "chegar". Assim a
# árvore recebe o DYNAMIC_CHANGE com o robô a caminho da estação que vai ser
# bloqueada. Guarda em "disparos" onde estava o objetivo nessa hora.
def evento_a_caminho_de(avaliador, estacao, disparos):
    import math

    def ao_mover(x, y):
        alvo = avaliador.stations[estacao]
        if disparos or math.hypot(x - alvo['x'], y - alvo['y']) > 0.6:
            return
        disparos.append((x, y))
        avaliador.dynamic_event_delay_sec = 0.0
        fim = time.monotonic() + 5.0
        while not avaliador.dynamic_sent and time.monotonic() < fim:
            time.sleep(0.02)
        time.sleep(0.5)   # a árvore reage com o robô ainda a caminho
    return ao_mover


# Roda um cenário inteiro (avaliador + Gazebo de mentira + "alvo") e devolve um
# dict com o resultado. "alvo": 'protocolo' (teste do cliente, issue 06),
# 'arvore' (árvore em py_trees, issue 07) ou 'bt' (árvore no BehaviorTree.CPP).
# "evento_a_caminho": estação em cuja primeira ida o evento dinâmico é disparado
# (issue 08; use com um atraso_evento grande, para o evento não vir antes).
def rodar(alvo='protocolo', prazo=60.0, atraso_teleporte=0.0, falhas=0, falhar_no=1,
          deslocar_no=0, evento_a_caminho=None, **kw):
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from warehouse_task_challenge.evaluator import WarehouseEvaluator

    rclpy.init(args=argumentos_avaliador(**kw))
    avaliador = WarehouseEvaluator()
    gazebo = GazeboFalso(atraso=atraso_teleporte, falhas=falhas, falhar_no=falhar_no,
                         deslocar_no=deslocar_no)
    disparos = []
    if evento_a_caminho:
        gazebo.ao_mover = evento_a_caminho_de(avaliador, evento_a_caminho, disparos)
    executor = MultiThreadedExecutor()
    executor.add_node(avaliador)
    executor.add_node(gazebo)
    if alvo == 'protocolo':
        from projeto_final.cliente_avaliador import TesteProtocolo
        no = Node('cliente_avaliador')
        executor.add_node(no)
        teste = TesteProtocolo(no)
        executar, estado = teste.executar, teste.cliente.estado
        extra = lambda: {'testes': teste.testes}  # noqa: E731
    elif alvo == 'arvore':
        import time
        from projeto_final.arvore_tarefa import NoArvore
        no = NoArvore()
        executor.add_node(no)
        estado = no.ctx.estado

        def executar():
            while not no.terminou:
                time.sleep(0.05)
            return 0 if str(estado.motivo_fim).startswith('COMPLETED') else 1

        def extra():
            from projeto_final.arvore_tarefa import historico
            return {'historico': historico(no.ctx), 'pedidos': gazebo.pedidos,
                    'ordem': no.ctx.ordem}
    elif alvo == 'bt':
        # Árvore no BehaviorTree.CPP: as habilidades (Python) neste processo e o
        # executor da árvore (C++, arvore_bt) em outro, no mesmo domínio ROS.
        import subprocess
        import time
        from ament_index_python.packages import get_package_prefix
        from projeto_final.habilidades import ServidorHabilidades
        no = ServidorHabilidades()
        executor.add_node(no)
        estado = no.ctx.estado
        prefixo = Path(get_package_prefix('projeto_final_bt'))
        programa = prefixo / 'lib' / 'projeto_final_bt' / 'arvore_bt'
        arvore = subprocess.Popen([str(programa), '--ros-args', '-p', 'groot:=false'],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        def executar():
            while not no.terminou:
                time.sleep(0.05)
            try:
                arvore.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                arvore.kill()
            return 0 if str(estado.motivo_fim).startswith('COMPLETED') else 1

        def extra():
            from projeto_final.habilidades import historico
            if arvore.poll() is None:
                arvore.kill()
            return {'historico': historico(no.ctx), 'pedidos': gazebo.pedidos,
                    'ordem': no.ctx.ordem, 'codigo_arvore': arvore.returncode}
    else:
        raise ValueError(alvo)
    threading.Thread(target=executor.spin, daemon=True).start()
    resultado = []
    linha = threading.Thread(target=lambda: resultado.append(executar()), daemon=True)
    linha.start()
    linha.join(prazo)
    saida = {
        'terminou': bool(resultado), 'codigo': resultado[0] if resultado else None,
        'motivo_fim': estado.motivo_fim, 'concluidas': sorted(estado.concluidas),
        'dinamico': estado.dinamico is not None, 'placar': estado.placar_final,
        'rejeicoes': [e.get('reason') for e in estado.rejeicoes],
        'movimentos': len(gazebo.movimentos),
        'evento_a_caminho': bool(disparos),
        'bloqueada': avaliador.dynamic_blocked_station if avaliador.dynamic_sent else None,
    }
    saida.update(extra())
    return saida


# Uso: python3 gazebo_falso.py '{"alvo": "protocolo", ...}'. A última linha da
# saída é "RESULTADO <json>". Roda em processo separado porque as threads do DDS
# que sobram depois do rclpy travam o fork de outros testes (o do flake8).
if __name__ == '__main__':
    import json
    import os
    import sys
    sys.path.insert(0, str(RAIZ))
    resultado = rodar(**json.loads(sys.argv[1]))
    print('RESULTADO ' + json.dumps(resultado), flush=True)
    os._exit(0)
