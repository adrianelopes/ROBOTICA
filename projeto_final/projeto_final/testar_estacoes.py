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
# - Se o Nav2 desistir (com obstáculos móveis, um carrinho pode ocupar o
#   objetivo por alguns segundos), espera 2 s e manda de novo, até
#   tempo_max_estacao. A tabela mostra quantas tentativas foram ("chegou (2x)").
#   A árvore da missão (issue 07) precisa fazer o mesmo.
# - Chegada medida como o avaliador: ele trava o ARRIVED na primeira vez que o
#   robô passa a menos de 0,65 m da estação. A tabela mostra essa menor
#   distância e também a final.
# - Refúgio (issue 05): se o robô para dentro de uma faixa por onde o
#   rastreador já viu obstáculos móveis passarem (/obstaculos_moveis/faixas),
#   ele sai para o ponto livre mais perto fora dela (aproximacao.refugio). Parado
#   na faixa, o carrinho bate nele (aconteceu no PACK_A). Decide com a pose do
#   EKF (TF map -> chassis), não com a verdadeira.
# - Estação dentro de uma faixa (o PACK_A, na do carrinho do corredor central):
#   assim que a pose do EKF chega a CHEGADA_FAIXA dela, cancela o Nav2 e vai
#   para o refúgio. O avaliador já trava o ARRIVED (0,45 + 0,17 de erro máximo do
#   EKF < 0,65 m), e o robô não fica desacelerando no caminho do carrinho (ele
#   bateu duas vezes no robô parado ali).
# - Parado numa faixa durante a navegação (as recuperações do Nav2 giram e
#   esperam onde o robô estiver): depois de PARADO_FAIXA s, cancela, vai para o
#   refúgio e manda de novo. Um tambor chegou pelo lado cego (o lidar só vê 180°)
#   enquanto o robô girava na ponta da faixa dele.
# - "Chegou" do Nav2 com a pose do EKF a mais de CHEGADA_FALSA do objetivo conta
#   como falha (aconteceu com a CPU cheia: ele seguiu o caminho antigo).
# - Com iniciar_prova:=true chama /challenge04/start antes de sair (issue 05):
#   os obstáculos móveis do professor só andam depois desse início. Chamar de
#   novo com a prova já iniciada não muda nada, então dá para repetir voltas.
#
# Uso (arena e navegacao.launch.py abertos):
#   ros2 run projeto_final testar_estacoes --ros-args -p use_sim_time:=true
#   (com obstáculos: arena com perfil:=arena_obstaculos.yaml e -p iniciar_prova:=true)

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
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .aproximacao import ponto_de_aproximacao, refugio
from .conferir_mapa import carregar_mapa

# arrival_tolerance do challenge.yaml: distância máxima aceita pelo avaliador.
TOLERANCIA = 0.65
# Estação numa faixa de obstáculos móveis: distância (pose do EKF) em que já conta
# como chegada e o robô sai da faixa (0,45 + 0,17 de erro do EKF < TOLERANCIA).
CHEGADA_FAIXA = 0.45
# Um "chegou" com a pose do EKF mais longe que isto do objetivo é falso (o Nav2
# seguiu um caminho antigo) e conta como falha: manda de novo.
CHEGADA_FALSA = 0.50
# Robô numa faixa sem sair de um raio de 0,25 m por PARADO_FAIXA s (o Nav2 girando,
# esperando, oscilando ou dando ré nas recuperações dele), ou numa faixa por
# TEMPO_FAIXA s seguidos: cancela, vai para o refúgio e manda de novo. Atravessar
# uma faixa de frente leva uns 3 s.
PARADO_FAIXA = 3.0
TEMPO_FAIXA = 8.0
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
        # Chama /challenge04/start para os obstáculos móveis andarem (issue 05).
        self.iniciar_prova = bool(self.declare_parameter('iniciar_prova', False).value)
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
        # Faixas aprendidas pelo rastreador (transient-local, publicadas quando mudam).
        self.faixas = None
        self.create_subscription(OccupancyGrid, '/obstaculos_moveis/faixas', self._faixas_cb,
                                 qos_missao)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.menor = None   # menor distância real até a estação no trecho atual
        self.estacao = None

    # Guarda as coordenadas efetivas das estações e o cenário sorteado.
    def _missao_cb(self, msg):
        missao = json.loads(msg.data)
        self.estacoes = {nome: (d['x'], d['y']) for nome, d in missao['stations'].items()}
        self.cenario = missao.get('scenario') or {}

    # Guarda a posição verdadeira do robô (só para medir) e a menor distância
    # até a estação do trecho atual, como o avaliador.
    def _real_cb(self, msg):
        if self.robot_name in msg.name:
            p = msg.pose[msg.name.index(self.robot_name)].position
            self.real = (p.x, p.y)
            if self.estacao is not None:
                d = math.hypot(p.x - self.estacao[0], p.y - self.estacao[1])
                self.menor = d if self.menor is None else min(self.menor, d)

    # Guarda as faixas como grade booleana (linha 0 no topo, como o mapa). Só o
    # núcleo (valor >= 80); a borda de custo menor em volta é só para o planejador.
    def _faixas_cb(self, msg):
        grade = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.faixas = (np.flipud(grade) >= 80, msg.info.resolution,
                       (msg.info.origin.position.x, msg.info.origin.position.y))

    # Diz se há faixa a menos de "raio" m de (x, y).
    def _na_faixa(self, x, y, raio):
        if self.faixas is None:
            return False
        grade, resolucao, origem = self.faixas
        altura, largura = grade.shape
        c0 = int(math.floor((x - origem[0]) / resolucao))
        l0 = altura - 1 - int(math.floor((y - origem[1]) / resolucao))
        n = int(math.ceil(raio / resolucao))
        c1, c2 = max(0, c0 - n), min(largura, c0 + n + 1)
        l1, l2 = max(0, l0 - n), min(altura, l0 + n + 1)
        if c1 >= c2 or l1 >= l2:
            return False
        cs, ls = np.meshgrid(np.arange(c1, c2), np.arange(l1, l2))
        perto = np.hypot(cs - c0, ls - l0) * resolucao <= raio
        return bool((grade[l1:l2, c1:c2] & perto).any())

    # Pose estimada do robô (EKF global), ou None.
    def _pose_estimada(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'chassis', Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    # Se o robô parou numa faixa de obstáculos móveis, vai para o refúgio mais perto.
    # Devolve o texto para a tabela ('' se não precisou).
    def _sair_da_faixa(self, nome):
        pose = self._pose_estimada()
        if pose is None or not self._na_faixa(*pose, 0.35):
            return ''
        mapa, resolucao, origem = self.mapa
        ponto = refugio(mapa, self._na_faixa, *pose, resolucao, origem)
        if ponto is None:
            self.warn(f'{nome}: na faixa de obstáculos móveis e sem refúgio perto.')
            return ' +sem refúgio'
        self.info(f'{nome}: parou na faixa de obstáculos móveis; saindo para '
                  f'({ponto[0]:.2f}, {ponto[1]:.2f}).')
        inicio = self.get_clock().now()
        # Logo depois de um cancelamento, o bt_navigator às vezes encerra o pedido
        # novo na hora (aconteceu: o robô nem saía e o ciclo se repetia). Espera o
        # cancelamento assentar e manda de novo enquanto o robô não chegar perto.
        self._esperar(0.5)
        for _ in range(3):
            if self.goToPose(self._objetivo(*ponto)):
                while not self.isTaskComplete():
                    if self._segundos_desde(inicio) > 20.0:
                        self.cancelTask()
                        return ' +refúgio'
            pose = self._pose_estimada()
            if pose is None or math.hypot(pose[0] - ponto[0], pose[1] - ponto[1]) < 0.4:
                break
            self._esperar(0.5)
        return ' +refúgio'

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

    # Chama /challenge04/start: o avaliador começa a prova e os obstáculos andam.
    def _iniciar_prova(self):
        cliente = self.create_client(Trigger, '/challenge04/start')
        while rclpy.ok() and not cliente.wait_for_service(timeout_sec=1.0):
            self.info('Esperando /challenge04/start ...')
        futuro = cliente.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, futuro, timeout_sec=5.0)
        resposta = futuro.result() if futuro.done() else None
        if resposta is None or not resposta.success:
            self.warn('Prova não iniciada: ' + (resposta.message if resposta else 'sem resposta'))
        else:
            self.info('Prova iniciada: os obstáculos móveis estão andando.')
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
            self.info(f'{nome}: objetivo deslocado '
                      f'{math.hypot(alvo[0] - x, alvo[1] - y):.2f} m para o robô conseguir girar.')
        self.estacao, self.menor = (x, y), None
        inicio = self.get_clock().now()
        tentativas = 0
        while True:
            tentativas += 1
            if not self.goToPose(self._objetivo(*alvo)):
                return 'recusado', None, 0.0
            esgotou = perto = parado = False
            na_faixa = self._na_faixa(x, y, 0.35)
            ancora, desde, entrou = None, self._segundos_desde(inicio), None
            while not self.isTaskComplete():
                # Tempo de simulação: não depende de o computador estar lento.
                if self._segundos_desde(inicio) > self.tempo_max:
                    self.cancelTask()
                    esgotou = True
                    break
                pose = self._pose_estimada()
                if pose is None:
                    continue
                if na_faixa and math.hypot(pose[0] - x, pose[1] - y) <= CHEGADA_FAIXA:
                    self.cancelTask()
                    perto = True
                    break
                agora = self._segundos_desde(inicio)
                # 0,15 m (não 0,35): o refúgio fica a 0,55 m da faixa e o Nav2 dá
                # "chegou" a 0,25 m dele; com 0,35, o robô "chegava" ao refúgio ainda
                # contando como na faixa e o ciclo cancelar/refúgio se repetia.
                dentro = self._na_faixa(*pose, 0.15)
                entrou = (entrou if entrou is not None else agora) if dentro else None
                if ancora is None or math.hypot(pose[0] - ancora[0], pose[1] - ancora[1]) > 0.25:
                    ancora, desde = pose, agora
                if dentro and (agora - desde > PARADO_FAIXA or agora - entrou > TEMPO_FAIXA):
                    self.cancelTask()
                    parado = True
                    break
            # Depois de cancelar, getResult() ainda traz o status da tarefa anterior.
            if esgotou:
                resultado = 'tempo esgotado'
                break
            if perto:
                resultado = 'chegou'
                self.info(f'{nome}: a {CHEGADA_FAIXA} m pelo EKF, numa faixa; não espera parar.')
                break
            if parado:
                self.warn(f'{nome}: parado ou demorando numa faixa (tentativa '
                          f'{tentativas}); indo para o refúgio e tentando de novo.')
                self._sair_da_faixa(nome)
                continue
            resultado = NOMES_RESULTADO.get(self.getResult(), 'desconhecido')
            pose = self._pose_estimada()
            if resultado == 'chegou' and pose is not None:
                longe = math.hypot(pose[0] - alvo[0], pose[1] - alvo[1])
                if longe > CHEGADA_FALSA:
                    self.warn(f'{nome}: Nav2 disse "chegou" a {longe:.2f} m do objetivo; '
                              'conta como falha.')
                    resultado = 'falhou'
            if resultado != 'falhou' or self._segundos_desde(inicio) > self.tempo_max - 5.0:
                break
            # O Nav2 desiste quando um obstáculo móvel ocupa o objetivo ou o único
            # caminho (o planejador não acha rota). Ele passa em poucos segundos:
            # espera um pouco e manda de novo, até o tempo máximo da estação.
            self.warn(f'{nome}: Nav2 desistiu (tentativa {tentativas}); tentando de novo.')
            # Esperar dentro de uma faixa é pedir para ser atingido: sai dela antes.
            self._sair_da_faixa(nome)
            fim = self._segundos_desde(inicio) + 2.0
            while self._segundos_desde(inicio) < fim:
                rclpy.spin_once(self, timeout_sec=0.1)
        if tentativas > 1:
            resultado += f' ({tentativas}x)'
        duracao = self._segundos_desde(inicio)
        if resultado == 'chegou':
            resultado += self._sair_da_faixa(nome)
        self._esperar(0.5)  # pose verdadeira já parada
        menor, self.estacao = self.menor, None
        final = math.hypot(self.real[0] - x, self.real[1] - y) if self.real else None
        return resultado, menor, final, duracao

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
        if self.iniciar_prova:
            self._iniciar_prova()

        linhas = []
        for nome in self.ordem:
            if nome not in self.estacoes:
                self.warn(f'{nome} não existe na missão; pulando.')
                continue
            resultado, menor, final, duracao = self._visitar(nome)
            # Conta se o Nav2 concluiu E a pose real passou a menos da tolerância do
            # avaliador (ele trava o ARRIVED nessa hora, mesmo que o robô saia depois).
            ok = resultado.startswith('chegou') and menor is not None and menor < TOLERANCIA
            linhas.append((nome, resultado, menor, final, duracao, ok))
            texto = (f'{menor:.2f} m (final {final:.2f} m)' if menor is not None
                     else 'sem pose')
            situacao = 'ok' if ok else 'FALHA'
            self.info(f'{nome}: {resultado}, {texto}, {duracao:.0f} s -> {situacao}')

        print(f'\nCenário {self.cenario.get("mode", "?")}, semente {semente}')
        print(f'{"Estação":<8} {"Nav2":<22} {"Menor":>7} {"Final":>7} {"Tempo":>7}  Resultado')
        for nome, resultado, menor, final, duracao, ok in linhas:
            m = f'{menor:.2f} m' if menor is not None else '-'
            f = f'{final:.2f} m' if final is not None else '-'
            print(f'{nome:<8} {resultado:<22} {m:>7} {f:>7} {duracao:>5.0f} s  '
                  f'{"ok" if ok else "FALHA"}')
        acertos = sum(linha[5] for linha in linhas)
        total = sum(linha[4] for linha in linhas)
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
