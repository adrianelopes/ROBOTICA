# Testa a navegação: manda o Nav2 a cada estação e mede a chegada (issue 04).
#
# Escolhas (regras do professor):
# - As coordenadas das estações vêm de /challenge04/mission, que traz as
#   posições EFETIVAS. No modo aleatório (config/arena_navegacao.yaml) cada
#   estação anda até 0,25 m, então não usamos o stations.json fixo.
# - A pose verdadeira (/gazebo/model_states) é usada SÓ para medir a chegada,
#   como faz o avaliador. O robô navega só com o Nav2 e os EKFs.
# - O Nav2 vai ao PONTO DE APROXIMAÇÃO da estação (aproximacao.py): a própria
#   estação ou, se ela cair colada num painel, o ponto mais perto onde o robô
#   consegue girar para sair. A distância medida é sempre até a estação.
# - Não manda comandos ao avaliador (navigate/complete): isso é das issues 06 e 07.
#   Este nó é ferramenta de teste e não entra no launch da solução.
#
# Uso (arena e navegacao.launch.py abertos):
#   ros2 run projeto_final testar_estacoes --ros-args -p use_sim_time:=true

import json
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .aproximacao import ponto_de_aproximacao
from .conferir_mapa import carregar_mapa

# arrival_tolerance do challenge.yaml: distância máxima aceita pelo avaliador.
TOLERANCIA = 0.65
# Ordem de visita: passa por todas as estações e termina em HOME.
ORDEM_PADRAO = ['AUDIT', 'RACK_B', 'RACK_C', 'RACK_D', 'PACK_B', 'PACK_A', 'RACK_A', 'HOME']
NOMES_RESULTADO = {TaskResult.SUCCEEDED: 'chegou', TaskResult.CANCELED: 'cancelado',
                   TaskResult.FAILED: 'falhou', TaskResult.UNKNOWN: 'desconhecido'}


# Navegador do Nav2 que também escuta a missão e a pose verdadeira.
class TestarEstacoes(BasicNavigator):

    # Lê os parâmetros e assina a missão (transient-local) e o /gazebo/model_states.
    def __init__(self):
        super().__init__(node_name='testar_estacoes')
        self.robot_name = self.declare_parameter('robot_name', 'my_robot').value
        self.ordem = list(self.declare_parameter('estacoes', ORDEM_PADRAO).value)
        # Tempo máximo por estação, em segundos de simulação.
        self.tempo_max = float(self.declare_parameter('tempo_max_estacao', 120.0).value)
        # Mapa de navegação (o mesmo do Nav2), para calcular o ponto de aproximação.
        padrao = os.path.join(
            get_package_share_directory('projeto_final'), 'maps', 'galpao_nav.yaml')
        self.mapa = carregar_mapa(self.declare_parameter('mapa', padrao).value)
        self.estacoes = None
        self.cenario = None
        self.real = None
        # A missão é publicada uma vez, com durabilidade transient-local.
        qos_missao = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/challenge04/mission', self._missao_cb, qos_missao)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._real_cb, 10)

    # Guarda as coordenadas efetivas das estações e o cenário sorteado.
    def _missao_cb(self, msg):
        missao = json.loads(msg.data)
        self.estacoes = {nome: (d['x'], d['y']) for nome, d in missao['stations'].items()}
        self.cenario = missao.get('scenario') or {}

    # Guarda a posição verdadeira do robô (só para medir).
    def _real_cb(self, msg):
        if self.robot_name in msg.name:
            p = msg.pose[msg.name.index(self.robot_name)].position
            self.real = (p.x, p.y)

    # Processa as mensagens por alguns segundos.
    def _esperar(self, segundos):
        fim = time.monotonic() + segundos
        while time.monotonic() < fim:
            rclpy.spin_once(self, timeout_sec=0.1)

    # Monta o objetivo no frame map (= world). A orientação final não importa.
    def _objetivo(self, x, y):
        objetivo = PoseStamped()
        objetivo.header.frame_id = 'map'
        objetivo.header.stamp = self.get_clock().now().to_msg()
        objetivo.pose.position.x = float(x)
        objetivo.pose.position.y = float(y)
        objetivo.pose.orientation.w = 1.0
        return objetivo

    # Espera um nó do Nav2 ficar "active". Substitui o waitUntilNav2Active do
    # BasicNavigator, que espera a resposta do get_state sem prazo: se ela se
    # perde logo depois de o Nav2 subir, ele trava para sempre (aconteceu num
    # teste). Aqui cada pedido tem prazo e é repetido até o nó responder.
    def _esperar_ativo(self, nome):
        cliente = self.create_client(GetState, f'{nome}/get_state')
        while rclpy.ok():
            if cliente.wait_for_service(timeout_sec=1.0):
                futuro = cliente.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, futuro, timeout_sec=2.0)
                if futuro.done() and futuro.result().current_state.label == 'active':
                    break
            self.info(f'Esperando {nome} ficar ativo ...')
        self.destroy_client(cliente)

    # Segundos de simulação desde "inicio".
    def _segundos_desde(self, inicio):
        return (self.get_clock().now() - inicio).nanoseconds * 1e-9

    # Vai a uma estação e devolve (resultado, distância real final, tempo em s).
    def _visitar(self, nome):
        x, y = self.estacoes[nome]
        mapa, resolucao, origem = self.mapa
        alvo = ponto_de_aproximacao(mapa, x, y, resolucao, origem)
        if alvo is None:
            self.warn(f'{nome}: sem ponto de aproximação; indo à própria estação.')
            alvo = (x, y)
        elif alvo != (x, y):
            self.info(f'{nome}: objetivo deslocado {math.hypot(alvo[0] - x, alvo[1] - y):.2f} m '
                      'para o robô conseguir girar.')
        inicio = self.get_clock().now()
        if not self.goToPose(self._objetivo(*alvo)):
            return 'recusado', None, 0.0
        esgotou = False
        while not self.isTaskComplete():
            # Tempo de simulação: não depende de o computador estar lento.
            if self._segundos_desde(inicio) > self.tempo_max:
                self.cancelTask()
                esgotou = True
                break
        # Depois de cancelar, getResult() ainda traz o status da tarefa anterior.
        if esgotou:
            resultado = 'tempo esgotado'
        else:
            resultado = NOMES_RESULTADO.get(self.getResult(), 'desconhecido')
        duracao = self._segundos_desde(inicio)
        self._esperar(1.0)  # pose verdadeira já parada
        distancia = math.hypot(self.real[0] - x, self.real[1] - y) if self.real else None
        return resultado, distancia, duracao

    # Espera missão e Nav2, visita as estações e mostra a tabela. Devolve o código de saída.
    def executar(self):
        self.info('Esperando /challenge04/mission ...')
        while self.estacoes is None:
            rclpy.spin_once(self, timeout_sec=0.5)
        semente = self.cenario.get('seed')
        self.info(f'Cenário {self.cenario.get("mode", "?")}, semente {semente}.')
        # Sem AMCL: o "localizador" que precisa estar ativo é o map_server.
        for nome in ('map_server', 'bt_navigator'):
            self._esperar_ativo(nome)
        # Com use_sim_time o relógio vale 0 até chegar o primeiro /clock; medir o
        # tempo antes disso dava "103 s" num trecho de 7 s (e podia estourar o tempo_max).
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.info('Nav2 ativo.')

        linhas = []
        for nome in self.ordem:
            if nome not in self.estacoes:
                self.warn(f'{nome} não existe na missão; pulando.')
                continue
            resultado, distancia, duracao = self._visitar(nome)
            # Só conta se o Nav2 concluiu E a pose real ficou dentro da tolerância do avaliador.
            ok = resultado == 'chegou' and distancia is not None and distancia < TOLERANCIA
            linhas.append((nome, resultado, distancia, duracao, ok))
            texto = f'{distancia:.2f} m' if distancia is not None else 'sem pose'
            situacao = 'ok' if ok else 'FALHA'
            self.info(f'{nome}: {resultado}, {texto}, {duracao:.0f} s -> {situacao}')

        print(f'\nCenário {self.cenario.get("mode", "?")}, semente {semente}')
        print(f'{"Estação":<8} {"Nav2":<15} {"Distância":>9} {"Tempo":>7}  Resultado')
        for nome, resultado, distancia, duracao, ok in linhas:
            texto = f'{distancia:.2f} m' if distancia is not None else '-'
            print(f'{nome:<8} {resultado:<15} {texto:>9} {duracao:>5.0f} s  '
                  f'{"ok" if ok else "FALHA"}')
        acertos = sum(linha[4] for linha in linhas)
        total = sum(linha[3] for linha in linhas)
        print(f'{acertos}/{len(linhas)} estações a menos de {TOLERANCIA} m; '
              f'tempo total {total:.0f} s (simulação).')
        return 0 if linhas and acertos == len(linhas) else 1


# Sobe o nó, roda o teste e sai com 0 se todas as estações foram alcançadas.
def main(args=None):
    rclpy.init(args=args)
    no = TestarEstacoes()
    codigo = 1
    try:
        codigo = no.executar()
    except (KeyboardInterrupt, ExternalShutdownException):
        no.cancelTask()
    finally:
        no.destroy_node()
        rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == '__main__':
    main()
