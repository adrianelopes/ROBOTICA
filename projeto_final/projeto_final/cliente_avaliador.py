# Cliente do avaliador da prova (issue 06).
#
# A classe ClienteAvaliador é a única parte do pacote que conversa com o
# avaliador do professor (warehouse_task_challenge):
# - serviços (std_srvs/Trigger, resposta em JSON): start, get_task, get_mission,
#   get_score e reset;
# - comandos em /challenge04/commands: navigate, complete, submit_plan e replan_ack;
# - eventos de /challenge04/events, aplicados no EstadoProva (missao.py), que guarda
#   também as recusas (NAVIGATION_REJECTED, TASK_REJECTED, PLAN_INVALID ...);
# - missão em /challenge04/mission e placar em /challenge04/score (transient-local).
#
# Escolhas:
# - A classe não cria nó nem gira o executor: recebe o nó de quem a usa (a árvore da
#   issue 07 ou o teste abaixo). Os serviços são pedidos com call_async e nunca
#   bloqueiam, para a árvore continuar sendo "tickada".
# - Antes do primeiro comando esperamos o avaliador assinar /challenge04/commands:
#   uma mensagem publicada antes de o DDS ligar os dois lados se perde sem aviso.
# - Funciona nos dois modos do challenge.yaml: com require_plan_submission: true a
#   equipe envia o plano (e o replanejamento); com false o avaliador escolhe a ordem
#   (automatic_reference_order) e só aceita navigate para a estação que ele espera.
#
# O main() é um TESTE do protocolo, sem Nav2: faz a prova inteira mandando os
# comandos, e o robô vai às estações por teleporte (/gazebo/set_entity_state) ou
# pela mão de quem testa (teleporte:=false, com o teleop). Também manda de propósito
# dois comandos errados para conferir que as recusas chegam e são tratadas.
#
# Uso (arena e robô abertos; ver README, "Cliente do avaliador"):
#   ros2 run projeto_final cliente_avaliador --ros-args -p use_sim_time:=true

import json
import os
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import missao as m

PREFIXO = '/challenge04'
SERVICOS = ('start', 'reset', 'get_task', 'get_mission', 'get_score')


# Conversa com o avaliador do professor: serviços, comandos, eventos, missão e placar.
class ClienteAvaliador:

    # Cria clientes, publicador e assinaturas no nó "no".
    def __init__(self, no, prefixo=PREFIXO, log_eventos=True):
        self.no = no
        self.log_eventos = log_eventos
        self.estado = m.EstadoProva()
        self.missao = None     # último JSON da missão (tópico ou get_mission/get_task)
        self.placar = None     # último JSON de /challenge04/score
        self.clientes = {nome: no.create_client(Trigger, f'{prefixo}/{nome}')
                         for nome in SERVICOS}
        self.pub = no.create_publisher(String, f'{prefixo}/commands', 50)
        travado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        no.create_subscription(String, f'{prefixo}/mission', self._missao_cb, travado)
        no.create_subscription(String, f'{prefixo}/score', self._placar_cb, travado)
        no.create_subscription(String, f'{prefixo}/events', self._evento_cb, 50)

    # ---------- tópicos ----------

    def _missao_cb(self, msg):
        self.missao = json.loads(msg.data)

    def _placar_cb(self, msg):
        self.placar = json.loads(msg.data)

    def _evento_cb(self, msg):
        try:
            evento = json.loads(msg.data)
        except json.JSONDecodeError:
            self.no.get_logger().warning(f'Evento que não é JSON: {msg.data}')
            return
        self.estado.aplicar(evento)
        if not self.log_eventos:
            return
        texto = 'Avaliador: ' + m.descrever(evento)
        if evento.get('event') in m.REJEICOES:
            self.no.get_logger().warning(texto)
        else:
            self.no.get_logger().info(texto)

    # ---------- serviços ----------

    # Os cinco serviços existem e o avaliador já assina os comandos.
    def pronto(self):
        return (all(c.service_is_ready() for c in self.clientes.values())
                and self.pub.get_subscription_count() > 0)

    # Pede um serviço ("start", "get_task" ...) e devolve o Future, sem esperar.
    def pedir(self, nome):
        return self.clientes[nome].call_async(Trigger.Request())

    # Lê a resposta de um Future já concluído: (success, dados). "dados" é o JSON
    # da mensagem quando ela é JSON, senão o texto. Respostas de get_task e
    # get_mission também atualizam a missão guardada.
    def ler_resposta(self, futuro):
        resposta = futuro.result()
        if resposta is None:
            return False, 'sem resposta'
        try:
            dados = json.loads(resposta.message)
        except json.JSONDecodeError:
            dados = resposta.message
        if isinstance(dados, dict) and 'tasks' in dados and 'stations' in dados:
            self.missao = dados
        return bool(resposta.success), dados

    # ---------- comandos ----------

    # Publica um comando e devolve o número do último evento recebido: a resposta
    # do avaliador é procurada nos eventos que vierem depois dele.
    def enviar(self, texto):
        marca = self.estado.contador
        self.pub.publish(String(data=texto))
        self.no.get_logger().info(f'Comando: {texto}')
        return marca

    # Comando navigate: o avaliador passa a acompanhar a chegada à estação.
    def navegar(self, estacao):
        return self.enviar(m.navigate(estacao))

    # Comando complete: registra a operação da tarefa.
    def concluir(self, tarefa):
        return self.enviar(m.complete(tarefa))

    # Comando submit_plan: a ordem das tarefas pendentes.
    def enviar_plano(self, ordem):
        return self.enviar(m.submit_plan(ordem))

    # Comando replan_ack: confirma o novo plano depois do evento dinâmico.
    def confirmar_replanejamento(self, motivo):
        return self.enviar(m.replan_ack(motivo))

    # ---------- missão ----------

    # Estações da missão (coordenadas efetivas), ou {} antes de ela chegar.
    def estacoes(self):
        return self.missao['stations'] if self.missao else {}

    # Tarefas da missão, ou [] antes de ela chegar.
    def tarefas(self):
        return self.missao['tasks'] if self.missao else []

    # Coordenadas (x, y) de uma estação.
    def xy(self, estacao):
        e = self.estacoes()[estacao]
        return float(e['x']), float(e['y'])

    # Tarefas concluídas: as do avaliador (missão) mais as dos eventos.
    def concluidas(self):
        feitas = set(self.missao.get('completed_tasks', [])) if self.missao else set()
        return feitas | self.estado.concluidas

    # Estações bloqueadas: as da missão mais as dos eventos.
    def bloqueadas(self):
        feitas = set(self.missao.get('blocked_stations', [])) if self.missao else set()
        return feitas | self.estado.bloqueadas

    # True se a equipe envia o plano (require_plan_submission do challenge.yaml).
    def plano_da_equipe(self):
        return bool(self.missao and self.missao.get('require_plan_submission'))

    # Ordem escolhida pelo avaliador no modo automático.
    def ordem_automatica(self):
        return list((self.missao or {}).get('automatic_reference_order') or [])


# ====================== Teste do protocolo (sem Nav2) ======================

class TesteProtocolo:

    def __init__(self, no):
        from .teleporte import Teleporte
        self.no = no
        self.log = no.get_logger()
        self.cliente = ClienteAvaliador(no)
        robot_name = no.declare_parameter('robot_name', 'my_robot').value
        self.usar_teleporte = bool(no.declare_parameter('teleporte', True).value)
        self.testar_rejeicoes = bool(no.declare_parameter('testar_rejeicoes', True).value)
        self.iniciar = bool(no.declare_parameter('iniciar_prova', True).value)
        self.prazo_chegada = float(no.declare_parameter('prazo_chegada', 300.0).value)
        padrao = os.path.join(get_package_share_directory('projeto_final'),
                              'maps', 'galpao_nav.yaml')
        self.caminho_mapa = no.declare_parameter('mapa', padrao).value
        self.teleporte = Teleporte(no, robot_name)
        self.mapa = None
        self.ordem = []
        self.testes = []   # (descrição, ok)

    # Espera "condicao()" ficar verdadeira (tempo de parede). Devolve se ficou.
    def esperar(self, condicao, prazo=None, aviso=None, intervalo_aviso=10.0):
        inicio = ultimo = time.monotonic()
        while rclpy.ok():
            if condicao():
                return True
            agora = time.monotonic()
            if prazo is not None and agora - inicio > prazo:
                return False
            if aviso and agora - ultimo > intervalo_aviso:
                self.log.info(aviso)
                ultimo = agora
            time.sleep(0.05)
        return False

    # Chama um serviço e espera a resposta: (success, dados).
    def chamar(self, nome, prazo=5.0):
        futuro = self.cliente.pedir(nome)
        if not self.esperar(futuro.done, prazo):
            return False, 'sem resposta em %.0f s' % prazo
        return self.cliente.ler_resposta(futuro)

    # Manda um comando e espera um dos eventos "tipos" (com o filtro). None se não vier.
    def mandar(self, envio, tipos, filtro=None, prazo=5.0):
        marca = envio()
        resposta = []

        # Guarda a resposta assim que ela chega (condição do esperar).
        def chegou():
            evento = self.cliente.estado.resposta(marca, tipos, filtro)
            if evento is not None:
                resposta.append(evento)
            return bool(resposta)
        self.esperar(chegou, prazo)
        return resposta[0] if resposta else None

    # Onde o robô está (pose verdadeira, só neste teste), ou HOME.
    def posicao(self):
        if self.teleporte.real is not None:
            return self.teleporte.real[:2]
        return self.cliente.xy('HOME')

    # Calcula e envia o plano (modo da equipe) ou lê a ordem do avaliador (automático).
    def planejar(self, motivo):
        ok, dados = self.chamar('get_task')
        if not ok:
            self.log.error(f'get_task falhou: {dados}')
            return False
        if not self.cliente.plano_da_equipe():
            self.ordem = self.cliente.ordem_automatica()
            self.log.info(f'Modo automático: ordem do avaliador {self.ordem}.')
            return bool(self.ordem)
        self.ordem = m.ordem_otima(dados['tasks'], dados['stations'], self.posicao(),
                                   dados.get('completed_tasks', []))
        evento = self.mandar(lambda: self.cliente.enviar_plano(self.ordem),
                             ('PLAN_ACCEPTED', 'PLAN_INVALID', 'PLAN_REJECTED'))
        aceito = evento is not None and evento['event'] == 'PLAN_ACCEPTED'
        self.log.info(f'Plano {self.ordem}: {"aceito" if aceito else "RECUSADO"} '
                      f'(eficiência {evento.get("route_efficiency_ratio") if evento else "-"}).')
        if aceito and motivo == 'DYNAMIC':
            evento = self.mandar(
                lambda: self.cliente.confirmar_replanejamento('plano refeito apos bloqueio'),
                ('REPLAN_ACKNOWLEDGED', 'REPLAN_ACK_REJECTED'))
            aceito = evento is not None and evento['event'] == 'REPLAN_ACKNOWLEDGED'
            self.log.info(f'Replanejamento {"confirmado" if aceito else "RECUSADO"}.')
        return aceito

    # Leva o robô à estação: teleporte (ponto de aproximação) ou mão de quem testa.
    def mover(self, estacao):
        x, y = self.cliente.xy(estacao)
        if not self.usar_teleporte:
            return self.esperar(lambda: self.cliente.estado.chegou_em(estacao),
                                self.prazo_chegada,
                                f'Leve o robô até {estacao} ({x:.2f}, {y:.2f}) com o teleop.')
        from .aproximacao import ponto_de_aproximacao
        from .conferir_mapa import carregar_mapa
        if self.mapa is None:
            self.mapa = carregar_mapa(self.caminho_mapa)
        mapa, resolucao, origem = self.mapa
        alvo = ponto_de_aproximacao(mapa, x, y, resolucao, origem) or (x, y)
        futuro = self.teleporte.mover(*alvo)
        if not self.esperar(futuro.done, 5.0) or not futuro.result().success:
            self.log.error(f'Teleporte para {estacao} falhou.')
            return False
        return self.esperar(lambda: self.cliente.estado.chegou_em(estacao), 5.0)

    # Comandos errados de propósito: o avaliador deve recusar e nada pode mudar.
    def conferir_rejeicoes(self):
        evento = self.mandar(lambda: self.cliente.navegar('ESTACAO_INEXISTENTE'),
                             ('NAVIGATION_REJECTED',))
        self.testes.append(('navigate para estação inexistente é recusado',
                            evento is not None and evento.get('reason') == 'unknown_station'))
        primeira = self.ordem[0]
        evento = self.mandar(lambda: self.cliente.concluir(primeira), ('TASK_REJECTED',),
                             lambda e: e.get('task_id') == primeira)
        self.testes.append((f'complete {primeira} antes de chegar é recusado', evento is not None))
        evento = self.mandar(lambda: self.cliente.enviar('{"action": "voar"}'),
                             ('COMMAND_REJECTED',))
        self.testes.append(('ação desconhecida é recusada', evento is not None))

    # Faz uma tarefa: navigate, chegada (ARRIVED) e complete. Devolve se concluiu.
    def fazer(self, tarefa):
        estado, estacao, tid = self.cliente.estado, tarefa['station'], tarefa['id']
        if not estado.chegou_em(estacao):
            evento = self.mandar(lambda: self.cliente.navegar(estacao),
                                 ('NAVIGATION_REQUESTED', 'NAVIGATION_REJECTED'),
                                 lambda e: e.get('station') == estacao)
            if evento is None or evento['event'] == 'NAVIGATION_REJECTED':
                motivo = evento.get('reason') if evento else 'sem resposta'
                self.log.warning(f'navigate {estacao} recusado ({motivo}); refazendo o plano.')
                self.planejar('DYNAMIC' if estado.dinamico else 'INITIAL')
                return False
            if not self.mover(estacao):
                self.log.warning(f'{estacao}: o avaliador não marcou a chegada.')
                return False
        evento = self.mandar(lambda: self.cliente.concluir(tid),
                             ('TASK_COMPLETED', 'TASK_REJECTED'),
                             lambda e: e.get('task_id') == tid)
        if evento is None or evento['event'] == 'TASK_REJECTED':
            self.log.warning(f'{tid} não foi concluída: {evento.get("reason") if evento else "-"}')
            return False
        # O avaliador só mantém a chegada se a próxima tarefa for na mesma estação.
        proxima = m.proxima_tarefa(self.ordem, self.cliente.tarefas(),
                                   self.cliente.concluidas(), self.cliente.bloqueadas())
        if proxima is None or proxima['station'] != estacao:
            estado.esquecer_alvo()
        return True

    # Faz a prova inteira: missão, start, plano, recusas provocadas e as tarefas.
    def executar(self):
        self.log.info('Esperando o avaliador (serviços e /challenge04/commands) ...')
        self.esperar(self.cliente.pronto, aviso='Esperando o avaliador ...')
        ok, missao = self.chamar('get_mission')
        self.testes.append(('get_mission responde', ok))
        if not ok or not isinstance(missao, dict):
            self.log.error(f'get_mission falhou: {missao}')
            return self.resumo()
        self.log.info(f'Missão: modo {missao.get("evaluation_mode")}, cenário '
                      f'{missao.get("scenario", {}).get("mode")}, evento dinâmico '
                      f'{missao.get("dynamic_event_enabled")}, '
                      f'{len(missao.get("tasks", []))} tarefas.')
        for t in missao.get('tasks', []):
            e = missao['stations'][t['station']]
            self.log.info(f'  {t["id"]} {t["type"]:<7} {t.get("item") or "-":<6} '
                          f'{t["station"]} ({e["x"]:.2f}, {e["y"]:.2f}) '
                          f'depende de {t["depends_on"] or "-"}')
        ok, tarefa = self.chamar('get_task')
        self.testes.append(('get_task responde', ok))
        self.log.info(f'Liberadas: {tarefa.get("ready_tasks")}.')
        if self.usar_teleporte:
            self.esperar(lambda: self.teleporte.pronto() and self.teleporte.real is not None,
                         aviso='Esperando /gazebo/set_entity_state e o robô no Gazebo ...')
        if self.iniciar:
            ok, texto = self.chamar('start')
            self.testes.append(('start aceito', ok))
            self.log.info(f'start: {texto}')
            if not ok:
                return 1
        self.esperar(lambda: self.cliente.estado.iniciada, 5.0)
        self.testes.append(('plano inicial aceito', self.planejar('INITIAL')))
        if self.testar_rejeicoes:
            self.conferir_rejeicoes()

        estado = self.cliente.estado
        while rclpy.ok() and not estado.finalizada:
            if estado.dinamico and not estado.replanejado:
                self.log.info(f'Evento dinâmico: {estado.dinamico.get("message")}')
                estado.replanejado = True
                self.testes.append(('replanejamento aceito', self.planejar('DYNAMIC')))
                continue
            tarefa = m.proxima_tarefa(self.ordem, self.cliente.tarefas(),
                                      self.cliente.concluidas(), self.cliente.bloqueadas())
            if tarefa is None:
                # Missão inicial feita: espera o evento dinâmico ou o fim.
                self.esperar(lambda: estado.finalizada or
                             (estado.dinamico and not estado.replanejado), 1.0)
                continue
            self.fazer(tarefa)
        return self.resumo()

    # Mostra as conferências e o placar; devolve 0 se tudo deu certo.
    def resumo(self):
        estado = self.cliente.estado
        placar = estado.placar_final or self.cliente.placar or {}
        print('\n=== Teste do cliente do avaliador (issue 06) ===')
        for texto, ok in self.testes:
            print(f'  [{"ok" if ok else "FALHA"}] {texto}')
        print(f'Fim: {estado.motivo_fim}; concluídas {sorted(estado.concluidas)}')
        print(f'Recusas recebidas: {len(estado.rejeicoes)} '
              f'({", ".join(e.get("reason", e["event"]) for e in estado.rejeicoes) or "-"})')
        print(f'Placar: {placar.get("total")} de {placar.get("maximum")} '
              f'em {placar.get("elapsed_sec")} s')
        for nome, valor in (placar.get('components') or {}).items():
            print(f'  {nome}: {valor}')
        tudo_ok = all(ok for _, ok in self.testes)
        return 0 if tudo_ok and str(estado.motivo_fim).startswith('COMPLETED') else 1


def main(args=None):
    rclpy.init(args=args)
    no = Node('cliente_avaliador')
    teste = TesteProtocolo(no)
    executor = MultiThreadedExecutor()
    executor.add_node(no)
    linha = threading.Thread(target=executor.spin, daemon=True)
    linha.start()
    codigo = 1
    try:
        codigo = teste.executar()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        no.destroy_node()
        rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == '__main__':
    main()
