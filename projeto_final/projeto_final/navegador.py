# Navegadores usados pela árvore da tarefa (issue 07).
#
# A árvore é "tickada" num timer e nenhum nó dela pode bloquear. Por isso não
# usamos o BasicNavigator (testar_estacoes), que gira o executor por conta
# própria dentro do goToPose: aqui o objetivo vai pela ação navigate_to_pose
# com chamadas assíncronas, e a árvore só consulta estado().
#
# Dois navegadores com a mesma interface:
# - NavegadorNav2: o da prova. Pose pelo EKF (TF map -> chassis), faixas de
#   obstáculos móveis do rastreador (issue 05) e refúgio fora delas.
# - NavegadorTeleporte: só para testar a árvore sem Nav2 (a issue 07 pede testar
#   T1 a T5 teletransportando o robô com /gazebo/set_entity_state).
#
# Interface: pronto(), pose(), ir(x, y), estado() ('parado', 'indo', 'chegou' ou
# 'falhou'), cancelar(), na_faixa(x, y, raio) e refugio(x, y).

import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .aproximacao import refugio
from .teleporte import Teleporte

# Logo depois de um cancelamento o bt_navigator às vezes encerra na hora o pedido
# novo (visto no testar_estacoes, issue 05): o objetivo seguinte espera isto (s).
ESPERA_APOS_CANCELAR = 0.5
# Nós do Nav2 que precisam estar "active" (sem AMCL, o localizador é o map_server).
NOS_NAV2 = ('map_server', 'bt_navigator')
# Prazo (s, de parede) da resposta de cada pergunta "o nó está ativo?".
ESPERA_GET_STATE = 2.0


# Navegador da prova: objetivos pela ação navigate_to_pose do Nav2, sem bloquear.
class NavegadorNav2:

    def __init__(self, no, mapa):
        self.no = no
        self.mapa = mapa   # (imagem, resolução, origem) do mapa de navegação
        self.acao = ActionClient(no, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, no)
        travado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.faixas = None
        no.create_subscription(OccupancyGrid, '/obstaculos_moveis/faixas', self._faixas_cb,
                               travado)
        self._estados = {nome: no.create_client(GetState, f'{nome}/get_state')
                         for nome in NOS_NAV2}
        self._consultas = {}
        self._ativos = set()
        self._estado = 'parado'
        self._id = 0            # muda a cada objetivo: respostas antigas são ignoradas
        self._handle = None
        self._pendente = None   # objetivo esperando o fim de um cancelamento
        self._cancelou_em = None
        no.create_timer(0.1, self._enviar_pendente)

    # ---------- prontidão ----------

    # Nav2 ativo, ação disponível e pose do EKF existindo. Consulta o estado dos
    # nós sem bloquear (cada chamada só olha a resposta da anterior). Cada pergunta
    # tem prazo (ESPERA_GET_STATE) e é repetida: o DDS às vezes perde a resposta
    # ("failed to send response to /bt_navigator/get_state"), e sem prazo a árvore
    # ficava esperando para sempre com o Nav2 já ativo (issue 09).
    def pronto(self):
        agora = self._agora_parede()
        for nome, cliente in self._estados.items():
            if nome in self._ativos:
                continue
            consulta = self._consultas.get(nome)
            if consulta is None:
                if cliente.service_is_ready():
                    self._consultas[nome] = (cliente.call_async(GetState.Request()), agora)
                continue
            futuro, desde = consulta
            if futuro.done():
                del self._consultas[nome]
                resposta = futuro.result()
                if resposta is not None and resposta.current_state.label == 'active':
                    self._ativos.add(nome)
            elif agora - desde > ESPERA_GET_STATE:
                cliente.remove_pending_request(futuro)
                del self._consultas[nome]
        return (len(self._ativos) == len(NOS_NAV2) and self.acao.server_is_ready()
                and self.pose() is not None)

    # ---------- pose e faixas ----------

    # Pose estimada (EKF global, TF map -> chassis), ou None.
    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'chassis', Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    # Guarda as faixas como grade booleana (linha 0 no topo, como o mapa). Só o
    # núcleo (>= 80); a borda de custo menor é só para o planejador.
    def _faixas_cb(self, msg):
        grade = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.faixas = (np.flipud(grade) >= 80, msg.info.resolution,
                       (msg.info.origin.position.x, msg.info.origin.position.y))

    # Diz se há faixa a menos de "raio" m de (x, y). Mesmo cálculo do testar_estacoes.
    def na_faixa(self, x, y, raio):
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

    # Ponto livre mais perto de (x, y) fora das faixas (aproximacao.refugio), ou None.
    def refugio(self, x, y):
        mapa, resolucao, origem = self.mapa
        return refugio(mapa, self.na_faixa, x, y, resolucao, origem)

    # ---------- objetivo ----------

    # Situação do objetivo atual: 'parado', 'indo', 'chegou' ou 'falhou'.
    def estado(self):
        return self._estado

    # Manda o Nav2 a (x, y) no frame map. A orientação final não importa.
    def ir(self, x, y):
        self.cancelar()
        self._estado = 'indo'
        agora = self._agora()
        if self._cancelou_em is not None and agora - self._cancelou_em < ESPERA_APOS_CANCELAR:
            self._pendente = (x, y)
        else:
            self._mandar(x, y)

    def _agora(self):
        return self.no.get_clock().now().nanoseconds * 1e-9

    # Tempo de parede: o relógio da simulação ainda pode estar parado no começo.
    @staticmethod
    def _agora_parede():
        return time.monotonic()

    def _enviar_pendente(self):
        if self._pendente is not None and (
                self._agora() - self._cancelou_em >= ESPERA_APOS_CANCELAR):
            x, y = self._pendente
            self._pendente = None
            self._mandar(x, y)

    def _mandar(self, x, y):
        objetivo = NavigateToPose.Goal()
        objetivo.pose = PoseStamped()
        objetivo.pose.header.frame_id = 'map'
        objetivo.pose.header.stamp = self.no.get_clock().now().to_msg()
        objetivo.pose.pose.position.x = float(x)
        objetivo.pose.pose.position.y = float(y)
        objetivo.pose.pose.orientation.w = 1.0
        meu = self._id
        futuro = self.acao.send_goal_async(objetivo)
        futuro.add_done_callback(lambda f: self._aceito(f, meu))

    def _aceito(self, futuro, meu):
        handle = futuro.result()
        if meu != self._id:
            # Objetivo cancelado antes de ser aceito: cancela no Nav2 também.
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self._estado = 'falhou'
            return
        self._handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._terminou(f, meu))

    def _terminou(self, futuro, meu):
        if meu != self._id:
            return
        resultado = futuro.result()
        ok = resultado is not None and resultado.status == GoalStatus.STATUS_SUCCEEDED
        self._estado = 'chegou' if ok else 'falhou'
        self._handle = None

    # Cancela o objetivo atual (se houver).
    def cancelar(self):
        self._id += 1
        self._pendente = None
        if self._handle is not None or self._estado == 'indo':
            self._cancelou_em = self._agora()
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None
        self._estado = 'parado'


class NavegadorTeleporte:
    """Teleporta o robô (só testes): 'chega' assim que o Gazebo responde."""

    def __init__(self, no, robot_name='my_robot'):
        self.teleporte = Teleporte(no, robot_name)
        self._estado = 'parado'
        self._id = 0

    # Serviço de teleporte disponível e pose do robô conhecida.
    def pronto(self):
        return self.teleporte.pronto() and self.teleporte.real is not None

    # Pose verdadeira (é um teste; na prova a pose vem do EKF).
    def pose(self):
        return self.teleporte.real[:2] if self.teleporte.real is not None else None

    # No teste com teleporte não há faixas de obstáculos.
    def na_faixa(self, x, y, raio):
        return False

    # Nem refúgio.
    def refugio(self, x, y):
        return None

    # Situação do teleporte atual: 'parado', 'indo', 'chegou' ou 'falhou'.
    def estado(self):
        return self._estado

    # Teleporta o robô para (x, y); 'chegou' quando o Gazebo responde.
    def ir(self, x, y):
        self._id += 1
        meu = self._id
        self._estado = 'indo'
        futuro = self.teleporte.mover(x, y)
        futuro.add_done_callback(lambda f: self._terminou(f, meu))

    def _terminou(self, futuro, meu):
        if meu == self._id:
            resposta = futuro.result()
            self._estado = 'chegou' if resposta is not None and resposta.success else 'falhou'

    # Esquece o teleporte em andamento (a resposta dele será ignorada).
    def cancelar(self):
        self._id += 1
        self._estado = 'parado'
