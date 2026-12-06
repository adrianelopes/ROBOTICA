# Árvore de comportamentos da tarefa (issue 07).
#
# Biblioteca: py_trees (a de árvores de comportamento em Python mais usada no ROS 2;
# no Humble: sudo apt install ros-humble-py-trees, ou rosdep). Usa só o básico
# (Sequence, Selector, Inverter e Retry), que é igual nas versões 2.2 a 2.6.
#
# Árvore (? = condição; a ordem dos filhos é a prioridade):
#
#   Prova (sequência)
#   ├── Missão recebida?        (avaliador pronto e /challenge04/mission lida)
#   ├── Navegação pronta?       (Nav2 ativo e pose do EKF; ou o teleporte)
#   ├── Iniciar prova           (/challenge04/start)
#   └── Executar (seletor reativo: reavaliado a cada tick)
#       ├── Prova terminada?
#       ├── Replanejar (sequência; só quando o plano não é da fase atual)
#       │   ├── NÃO plano em dia?
#       │   ├── Consultar tarefas   (get_task)
#       │   ├── Enviar plano        (submit_plan; no modo automático, a ordem do avaliador)
#       │   └── Confirmar replanejamento (replan_ack, depois do evento dinâmico)
#       └── Fazer próxima tarefa (sequência)
#           ├── Escolher tarefa     (a primeira liberada do plano; espera se não há)
#           ├── Chegar (seletor)
#           │   ├── Já chegou?      (ARRIVED do avaliador para a estação)
#           │   ├── Ir (sequência)
#           │   │   ├── Pedir navegação (navigate; espera NAVIGATION_REQUESTED)
#           │   │   ├── Retry(Tentativa: Preparar nova tentativa -> Ir até a estação)
#           │   │   └── Esperar ARRIVED
#           │   └── Ir ao ponto exato (sequência): o Nav2 terminou sem ARRIVED
#           │       ├── Ir até a estação (exato)
#           │       └── Esperar ARRIVED
#           └── Concluir            (complete; espera TASK_COMPLETED)
#
# Escolhas:
# - Fluxo pedido na issue: navegar, esperar ARRIVED, concluir. Quem decide a
#   chegada é o avaliador (pose verdadeira); o "chegou" do Nav2 não basta.
# - Evento dinâmico: o ramo Replanejar tem prioridade sobre a tarefa. Quando chega
#   DYNAMIC_CHANGE, a tarefa em andamento é interrompida (o objetivo do Nav2 é
#   cancelado), o plano é refeito com as entregas redirecionadas e T6/T7, e a
#   tarefa recomeça pelo novo plano. Nunca mandamos navigate para uma estação
#   bloqueada (o avaliador tira os pontos do replanejamento).
# - Falhas do Nav2 (issue 05): até TENTATIVAS por chegada. Antes de tentar de novo,
#   sai da faixa de obstáculos móveis (refúgio) e espera 2 s. "Chegou" com a pose
#   do EKF longe do objetivo conta como falha. Parado numa faixa, cancela.
# - Estação numa faixa (PACK_A): assim que vem o ARRIVED, cancela o Nav2 e segue,
#   sem ficar desacelerando no caminho do carrinho.
# - A árvore roda num timer (tick a cada 0,1 s) e nenhum nó bloqueia: serviços e
#   objetivos são assíncronos. Tempos em tempo de simulação.
# - O mesmo código roda com o teleporte (navegacao:=teleporte), para testar T1 a T5
#   e o evento dinâmico sem o Nav2.
#
# Uso: ver README, "Árvore de comportamentos da tarefa (issue 07)".

import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
import py_trees
from py_trees.common import Status
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from . import missao as m
from .aproximacao import FOLGA_FAIXA, ponto_de_aproximacao

# Chegadas por estação antes de desistir e recomeçar a tarefa pelo navigate.
TENTATIVAS = 5
# Espera antes de uma nova tentativa (s): um obstáculo móvel que ocupava o objetivo passa.
PAUSA_NOVA_TENTATIVA = 2.0
# Quanto esperar o ARRIVED depois de o robô chegar, e a resposta de um comando (s).
ESPERA_ARRIVED = 3.0
ESPERA_RESPOSTA = 3.0
# Iguais ao testar_estacoes (issue 05).
CHEGADA_FALSA = 0.50
PARADO_FAIXA = 3.0
TEMPO_FAIXA = 8.0
RAIO_ESTACAO_NA_FAIXA = 0.35
TEMPO_REFUGIO = 20.0


# Estado compartilhado pelos nós da árvore.
class Contexto:

    def __init__(self, cliente, nav, mapa, agora, log, tempo_max_estacao=120.0,
                 iniciar_prova=True):
        self.cliente = cliente
        self.nav = nav
        self.mapa = mapa              # (imagem, resolução, origem) ou None
        self.agora = agora            # função: segundos (tempo do nó)
        self.log = log
        self.tempo_max_estacao = tempo_max_estacao
        self.iniciar_prova = iniciar_prova
        self.ordem = []               # plano em uso
        self.fase_planejada = None    # 'INITIAL' ou 'DYNAMIC' quando o plano da fase foi aceito
        self.tarefa = None            # tarefa atual (dict da missão)
        self.inicio_tarefa = None
        self.tentativa = 0            # tentativas de chegada na rodada atual (navigate)
        self.idas = {}                # tarefa -> objetivos mandados ao navegador, ao todo

    # Estado da prova, montado com os eventos do avaliador.
    @property
    def estado(self):
        return self.cliente.estado

    # Fase da missão: muda para DYNAMIC com o evento dinâmico.
    def fase(self):
        missao = self.cliente.missao or {}
        return 'DYNAMIC' if self.estado.dinamico or missao.get('phase') == 'DYNAMIC' else 'INITIAL'

    # Ponto para onde mandar o robô: o ponto de aproximação (issue 04) ou a estação.
    def alvo(self, estacao, exato=False):
        x, y = self.cliente.xy(estacao)
        if exato or self.mapa is None:
            return x, y
        mapa, resolucao, origem = self.mapa
        return ponto_de_aproximacao(mapa, x, y, resolucao, origem) or (x, y)

    # Onde o robô está (EKF) ou HOME, para planejar.
    def posicao(self):
        pose = self.nav.pose()
        return pose if pose is not None else self.cliente.xy('HOME')

    # Se o robô está a menos de FOLGA_FAIXA de uma faixa de obstáculos móveis, manda-o
    # ao refúgio mais perto, fora dela, e devolve o ponto. Senão (ou sem refúgio), None.
    def ir_ao_refugio(self):
        pose = self.nav.pose()
        if pose is None or not self.nav.na_faixa(*pose, FOLGA_FAIXA):
            return None
        ponto = self.nav.refugio(*pose)
        if ponto is not None:
            self.nav.ir(*ponto)
        return ponto


# Nó base: guarda o contexto.
class Acao(py_trees.behaviour.Behaviour):

    def __init__(self, nome, ctx):
        super().__init__(nome)
        self.ctx = ctx


# Condição: SUCCESS se funcao() for verdadeira, senão FAILURE.
class Condicao(Acao):

    def __init__(self, nome, ctx, funcao):
        super().__init__(nome, ctx)
        self.funcao = funcao

    def update(self):
        return Status.SUCCESS if self.funcao() else Status.FAILURE


# Espera algo ficar pronto (RUNNING até lá).
class Esperar(Acao):

    def __init__(self, nome, ctx, funcao, aviso):
        super().__init__(nome, ctx)
        self.funcao = funcao
        self.aviso = aviso
        self.ultimo = None

    def update(self):
        if self.funcao():
            return Status.SUCCESS
        agora = self.ctx.agora()
        if self.ultimo is None or agora - self.ultimo > 10.0:
            self.ctx.log.info(self.aviso)
            self.ultimo = agora
        return Status.RUNNING


# Comando ao avaliador com espera da resposta (um dos eventos "tipos"). Reenvia
# se ela não vier em ESPERA_RESPOSTA. Subclasses dizem o que mandar e o que fazer
# com a resposta.
class Comando(Acao):

    tipos = ()

    def initialise(self):
        self.marca = self.enviar()
        self.desde = self.ctx.agora()
        self.envios = 1

    def enviar(self):
        raise NotImplementedError

    def filtro(self, evento):
        return True

    def resposta(self, evento):
        raise NotImplementedError

    def update(self):
        evento = self.ctx.estado.resposta(self.marca, self.tipos, self.filtro)
        if evento is not None:
            return self.resposta(evento)
        if self.ctx.agora() - self.desde > ESPERA_RESPOSTA:
            if self.envios >= 3:
                self.ctx.log.warning(f'{self.name}: o avaliador não respondeu.')
                return Status.FAILURE
            self.marca, self.desde = self.enviar(), self.ctx.agora()
            self.envios += 1
        return Status.RUNNING


# ---------------- Preparação ----------------

class IniciarProva(Acao):

    def initialise(self):
        self.futuro = None
        self.proxima = 0.0

    def update(self):
        estado = self.ctx.estado
        if estado.finalizada:
            return Status.FAILURE
        if estado.iniciada:
            return Status.SUCCESS
        if not self.ctx.iniciar_prova:
            return Status.RUNNING   # alguém de fora chama /challenge04/start
        if self.futuro is None and self.ctx.agora() >= self.proxima:
            self.futuro = self.ctx.cliente.pedir('start')
        if self.futuro is not None and self.futuro.done():
            ok, texto = self.ctx.cliente.ler_resposta(self.futuro)
            self.futuro = None
            if ok:
                self.ctx.log.info(f'start: {texto}')
                estado.iniciada = True   # já iniciada antes não gera STARTED de novo
                return Status.SUCCESS
            self.ctx.log.warning(f'start recusado: {texto}')
            self.proxima = self.ctx.agora() + 2.0
        return Status.RUNNING


# ---------------- Replanejamento ----------------

class ConsultarTarefas(Acao):

    def initialise(self):
        self.futuro = self.ctx.cliente.pedir('get_task')

    def update(self):
        if not self.futuro.done():
            return Status.RUNNING
        ok, dados = self.ctx.cliente.ler_resposta(self.futuro)
        if not ok or not isinstance(dados, dict):
            self.ctx.log.warning(f'get_task falhou: {dados}')
            return Status.FAILURE
        return Status.SUCCESS


# Envia o plano: a ordem ótima das tarefas pendentes (modo da equipe) ou a do avaliador.
class EnviarPlano(Comando):

    tipos = ('PLAN_ACCEPTED', 'PLAN_INVALID', 'PLAN_REJECTED', 'PLAN_SUBMISSION_IGNORED')

    def initialise(self):
        cliente = self.ctx.cliente
        self.automatico = not cliente.plano_da_equipe()
        if self.automatico:
            self.ctx.ordem = cliente.ordem_automatica()
            self.ctx.log.info(f'Plano ({self.ctx.fase()}): ordem do avaliador {self.ctx.ordem}.')
            return
        missao = cliente.missao
        self.ordem = m.ordem_otima(missao['tasks'], missao['stations'], self.ctx.posicao(),
                                   cliente.concluidas())
        super().initialise()

    def enviar(self):
        return self.ctx.cliente.enviar_plano(self.ordem)

    def update(self):
        if self.automatico:
            # Mesmo vazia: falhar aqui faria a árvore consultar get_task a cada tick.
            return Status.SUCCESS
        return super().update()

    def resposta(self, evento):
        self.ctx.ordem = list(self.ordem)
        if evento['event'] == 'PLAN_ACCEPTED':
            self.ctx.log.info(f'Plano ({evento.get("phase")}) aceito: {self.ordem}, '
                              f'eficiência {evento.get("route_efficiency_ratio")}.')
        else:
            # Não deveria acontecer (o plano cobre as pendentes e respeita as
            # dependências). Segue com ele: o avaliador aceita navigate/complete
            # mesmo assim, e reenviar a cada tick travaria a missão.
            self.ctx.log.error(f'Plano recusado: {m.descrever(evento)}')
        return Status.SUCCESS


# Confirma o replanejamento (replan_ack) depois do evento dinâmico.
class ConfirmarReplanejamento(Comando):

    tipos = ('REPLAN_ACKNOWLEDGED', 'REPLAN_ACK_REJECTED', 'REPLAN_ACK_NOT_REQUIRED')

    def initialise(self):
        self.fase = self.ctx.fase()
        self.precisa = self.fase == 'DYNAMIC' and self.ctx.cliente.plano_da_equipe()
        if self.precisa:
            super().initialise()

    def enviar(self):
        bloqueada = (self.ctx.estado.dinamico or {}).get('blocked_station')
        return self.ctx.cliente.confirmar_replanejamento(
            f'plano refeito: {bloqueada} bloqueada, entregas redirecionadas')

    def update(self):
        if not self.precisa:
            return self.concluir()
        return super().update()

    def resposta(self, evento):
        if evento['event'] != 'REPLAN_ACKNOWLEDGED':
            self.ctx.log.error(f'Replanejamento: {m.descrever(evento)}')
        return self.concluir()

    # Marca o plano da fase atual como em dia (e o replanejamento como feito).
    def concluir(self):
        self.ctx.fase_planejada = self.fase
        if self.fase == 'DYNAMIC':
            self.ctx.estado.replanejado = True
        return Status.SUCCESS


# ---------------- Tarefa ----------------

class EscolherTarefa(Acao):

    def initialise(self):
        self.esperando = False
        self.refugio = False

    def update(self):
        ctx, cliente = self.ctx, self.ctx.cliente
        tarefa = m.proxima_tarefa(ctx.ordem, cliente.tarefas(), cliente.concluidas(),
                                  cliente.bloqueadas())
        if tarefa is not None:
            if ctx.tarefa is None or ctx.tarefa['id'] != tarefa['id']:
                ctx.inicio_tarefa = ctx.agora()
                self.ctx.log.info(f'Tarefa {tarefa["id"]}: {tarefa["type"]} '
                                  f'{tarefa.get("item") or ""} em {tarefa["station"]}.')
            ctx.tarefa = tarefa
            ctx.tentativa = 0
            return Status.SUCCESS
        if m.pendentes(cliente.tarefas(), cliente.concluidas()):
            # Há tarefa pendente fora do plano (missão mudou): refaz o plano.
            if ctx.fase_planejada is not None:
                ctx.log.warning('Plano sem tarefa liberada; refazendo.')
                ctx.fase_planejada = None
            return Status.RUNNING
        if not self.esperando:
            ctx.log.info('Missão atual concluída; esperando o evento dinâmico ou o fim.')
            self.esperando = True
        # Esperando: não fica parado numa faixa de obstáculos móveis.
        pose = ctx.nav.pose()
        if not self.refugio and pose is not None and ctx.nav.na_faixa(*pose, 0.15):
            ponto = ctx.nav.refugio(*pose)
            if ponto is not None:
                ctx.log.info(f'Esperando fora da faixa, em ({ponto[0]:.2f}, {ponto[1]:.2f}).')
                ctx.nav.ir(*ponto)
                self.refugio = True
        return Status.RUNNING

    def terminate(self, novo):
        if self.refugio and novo == Status.INVALID:
            self.ctx.nav.cancelar()


# Pede ao avaliador para acompanhar a chegada à estação da tarefa (navigate).
class PedirNavegacao(Comando):

    tipos = ('NAVIGATION_REQUESTED', 'NAVIGATION_REJECTED')

    def initialise(self):
        self.estacao = self.ctx.tarefa['station']
        self.bloqueada = self.estacao in self.ctx.cliente.bloqueadas()
        if not self.bloqueada:
            super().initialise()

    def enviar(self):
        return self.ctx.cliente.navegar(self.estacao)

    def filtro(self, evento):
        return evento.get('station') == self.estacao

    def update(self):
        if self.bloqueada:
            # Navigate para estação bloqueada custa os pontos do replanejamento.
            self.ctx.log.error(f'{self.estacao} está bloqueada; refazendo o plano.')
            self.ctx.fase_planejada = None
            return Status.FAILURE
        return super().update()

    def resposta(self, evento):
        if evento['event'] == 'NAVIGATION_REQUESTED':
            # Rodada nova de chegada: zera as tentativas e o prazo da estação.
            self.ctx.tentativa = 0
            self.ctx.inicio_tarefa = self.ctx.agora()
            return Status.SUCCESS
        # Modo automático com outra estação esperada, ou estação bloqueada: o plano
        # que temos está velho.
        self.ctx.fase_planejada = None
        return Status.FAILURE


# Antes de uma nova tentativa: sai da faixa de obstáculos (refúgio) e espera um pouco.
class PrepararNovaTentativa(Acao):

    def initialise(self):
        self.etapa = 'nada' if self.ctx.tentativa == 0 else 'refugio'
        self.desde = self.ctx.agora()
        if self.etapa == 'refugio':
            pose = self.ctx.nav.pose()
            ponto = None
            if pose is not None and self.ctx.nav.na_faixa(*pose, 0.35):
                ponto = self.ctx.nav.refugio(*pose)
            if ponto is not None:
                self.ctx.log.info(f'Saindo da faixa para ({ponto[0]:.2f}, {ponto[1]:.2f}) '
                                  'antes de tentar de novo.')
                self.ctx.nav.ir(*ponto)
            else:
                self.etapa = 'pausa'

    def update(self):
        agora = self.ctx.agora()
        if self.etapa == 'refugio':
            if self.ctx.nav.estado() == 'indo' and agora - self.desde < TEMPO_REFUGIO:
                return Status.RUNNING
            self.ctx.nav.cancelar()
            self.etapa, self.desde = 'pausa', agora
        if self.etapa == 'pausa' and agora - self.desde < PAUSA_NOVA_TENTATIVA:
            return Status.RUNNING
        return Status.SUCCESS

    def terminate(self, novo):
        if novo == Status.INVALID and self.etapa == 'refugio':
            self.ctx.nav.cancelar()


# Leva o robô à estação (ponto de aproximação ou exato) e trata as falhas do navegador.
class IrAteEstacao(Acao):

    def __init__(self, nome, ctx, exato=False):
        super().__init__(nome, ctx)
        self.exato = exato

    def initialise(self):
        ctx = self.ctx
        self.estacao = ctx.tarefa['station']
        self.xy = ctx.cliente.xy(self.estacao)
        self.alvo = ctx.alvo(self.estacao, self.exato)
        self.na_faixa = ctx.nav.na_faixa(*self.xy, RAIO_ESTACAO_NA_FAIXA)
        ctx.tentativa += 1
        tid = ctx.tarefa['id']
        ctx.idas[tid] = ctx.idas.get(tid, 0) + 1
        self.ancora = None
        self.desde = self.entrou = None
        desvio = math.hypot(self.alvo[0] - self.xy[0], self.alvo[1] - self.xy[1])
        ctx.log.info(f'Indo a {self.estacao} (tentativa {ctx.tentativa}'
                     f'{", ponto exato" if self.exato else ""}'
                     f'{f", objetivo deslocado {desvio:.2f} m" if desvio > 0.01 else ""}).')
        ctx.nav.ir(*self.alvo)

    def update(self):
        ctx = self.ctx
        agora = ctx.agora()
        if ctx.estado.finalizada:
            return Status.FAILURE
        if ctx.estado.chegou_em(self.estacao) and (self.na_faixa or self.exato):
            # O avaliador já marcou a chegada e a mantém mesmo que o robô saia dali
            # (enquanto a próxima tarefa for nesta estação). Numa faixa o robô não
            # para: vai para o refúgio e as tarefas são concluídas enquanto ele sai.
            # Parar aqui deixou o robô no caminho do carrinho durante três entregas
            # seguidas na PACK_A, e ele foi atingido (issue 09).
            ponto = ctx.ir_ao_refugio() if self.na_faixa else None
            if ponto is None:
                ctx.nav.cancelar()
                ctx.log.info(f'{self.estacao}: ARRIVED recebido; parando.')
            else:
                ctx.log.info(f'{self.estacao}: ARRIVED recebido; saindo da faixa para '
                             f'({ponto[0]:.2f}, {ponto[1]:.2f}).')
            return Status.SUCCESS
        if agora - ctx.inicio_tarefa > ctx.tempo_max_estacao:
            ctx.log.warning(f'{self.estacao}: tempo esgotado ({ctx.tempo_max_estacao:.0f} s).')
            return Status.FAILURE
        pose = ctx.nav.pose()
        if pose is not None and self._parado_na_faixa(pose, agora):
            ctx.log.warning(f'{self.estacao}: parado ou demorando numa faixa; cancelando.')
            return Status.FAILURE
        situacao = ctx.nav.estado()
        if situacao == 'indo':
            return Status.RUNNING
        if situacao == 'chegou':
            if pose is not None:
                longe = math.hypot(pose[0] - self.alvo[0], pose[1] - self.alvo[1])
                if longe > CHEGADA_FALSA:
                    ctx.log.warning(f'{self.estacao}: "chegou" a {longe:.2f} m do objetivo; '
                                    'conta como falha.')
                    return Status.FAILURE
            return Status.SUCCESS
        ctx.log.warning(f'{self.estacao}: navegação falhou (tentativa {ctx.tentativa}).')
        return Status.FAILURE

    # Numa faixa sem sair de um raio de 0,25 m por PARADO_FAIXA s, ou TEMPO_FAIXA s seguidos.
    def _parado_na_faixa(self, pose, agora):
        dentro = self.ctx.nav.na_faixa(*pose, 0.15)
        self.entrou = (self.entrou if self.entrou is not None else agora) if dentro else None
        if self.ancora is None or math.hypot(pose[0] - self.ancora[0],
                                             pose[1] - self.ancora[1]) > 0.25:
            self.ancora, self.desde = pose, agora
        return dentro and (agora - self.desde > PARADO_FAIXA or agora - self.entrou > TEMPO_FAIXA)

    def terminate(self, novo):
        if novo in (Status.FAILURE, Status.INVALID):
            self.ctx.nav.cancelar()


# Espera o ARRIVED do avaliador depois de o robô chegar (até ESPERA_ARRIVED s).
class EsperarChegada(Acao):

    def initialise(self):
        self.desde = self.ctx.agora()

    def update(self):
        estacao = self.ctx.tarefa['station']
        if self.ctx.estado.chegou_em(estacao):
            return Status.SUCCESS
        if self.ctx.agora() - self.desde > ESPERA_ARRIVED:
            self.ctx.log.warning(f'{estacao}: robô parou, mas o avaliador não mandou ARRIVED.')
            return Status.FAILURE
        return Status.RUNNING


# Conclui a tarefa (complete) e espera o TASK_COMPLETED.
class Concluir(Comando):

    tipos = ('TASK_COMPLETED', 'TASK_REJECTED')

    def initialise(self):
        self.tarefa = self.ctx.tarefa
        super().initialise()

    def enviar(self):
        return self.ctx.cliente.concluir(self.tarefa['id'])

    def filtro(self, evento):
        return evento.get('task_id') == self.tarefa['id']

    def resposta(self, evento):
        ctx, cliente, tid = self.ctx, self.ctx.cliente, self.tarefa['id']
        if evento['event'] == 'TASK_REJECTED' and evento.get('reason') != 'already_completed':
            ctx.log.warning(f'{tid} recusada ({evento.get("reason")}); refazendo a chegada.')
            return Status.FAILURE
        ctx.log.info(f'{tid} concluída ({self.tarefa["type"]} em {self.tarefa["station"]}).')
        # O avaliador só mantém o ARRIVED se a próxima tarefa for na mesma estação.
        proxima = m.proxima_tarefa(ctx.ordem, cliente.tarefas(), cliente.concluidas(),
                                   cliente.bloqueadas())
        if proxima is None or proxima['station'] != self.tarefa['station']:
            ctx.estado.esquecer_alvo()
        ctx.tarefa = None
        return Status.SUCCESS


# ---------------- Montagem ----------------

# Monta a árvore da tarefa (a mesma do desenho no topo do arquivo).
def criar_arvore(ctx):
    S, Sel = py_trees.composites.Sequence, py_trees.composites.Selector
    estado = ctx.estado

    # Já veio o ARRIVED para a estação da tarefa atual?
    def estacao_atual_chegou():
        return ctx.tarefa is not None and estado.chegou_em(ctx.tarefa['station'])

    replanejar = S('Replanejar', memory=False, children=[
        py_trees.decorators.Inverter('NÃO plano em dia?', Condicao(
            'Plano em dia?', ctx, lambda: ctx.fase_planejada == ctx.fase())),
        S('Refazer plano', memory=True, children=[
            ConsultarTarefas('Consultar tarefas', ctx),
            EnviarPlano('Enviar plano', ctx),
            ConfirmarReplanejamento('Confirmar replanejamento', ctx),
        ]),
    ])
    tentativa = py_trees.decorators.Retry('Até %d tentativas' % TENTATIVAS, S(
        'Tentativa', memory=True, children=[
            PrepararNovaTentativa('Preparar nova tentativa', ctx),
            IrAteEstacao('Ir até a estação', ctx),
        ]), TENTATIVAS)
    chegar = Sel('Chegar', memory=True, children=[
        Condicao('Já chegou?', ctx, estacao_atual_chegou),
        S('Ir', memory=True, children=[
            PedirNavegacao('Pedir navegação', ctx),
            tentativa,
            EsperarChegada('Esperar ARRIVED', ctx),
        ]),
        S('Ir ao ponto exato', memory=True, children=[
            IrAteEstacao('Ir até a estação (exato)', ctx, exato=True),
            EsperarChegada('Esperar ARRIVED (exato)', ctx),
        ]),
    ])
    tarefa = S('Fazer próxima tarefa', memory=True, children=[
        EscolherTarefa('Escolher tarefa', ctx),
        chegar,
        Concluir('Concluir', ctx),
    ])
    executar = Sel('Executar', memory=False, children=[
        Condicao('Prova terminada?', ctx, lambda: estado.finalizada),
        replanejar,
        tarefa,
    ])
    return S('Prova', memory=True, children=[
        Esperar('Missão recebida?', ctx,
                lambda: ctx.cliente.pronto() and ctx.cliente.missao is not None
                and ctx.agora() > 0.0,
                'Esperando o avaliador e a missão ...'),
        Esperar('Navegação pronta?', ctx, ctx.nav.pronto,
                'Esperando a navegação (Nav2 ativo e pose do EKF) ...'),
        IniciarProva('Iniciar prova', ctx),
        executar,
    ])


# Tarefas concluídas, pelos eventos: [(tarefa, estação, s desde o start, idas)].
# O tempo vem do carimbo dos eventos, o mesmo relógio (de parede) do avaliador.
def historico(ctx):
    inicio, linhas = None, []
    for _, evento in ctx.estado.eventos:
        if evento.get('event') == 'STARTED':
            inicio = evento.get('stamp_wall_sec')
        elif evento.get('event') == 'TASK_COMPLETED':
            tempo = evento.get('stamp_wall_sec', 0.0) - (inicio or 0.0)
            tid = evento.get('task_id')
            linhas.append((tid, evento.get('station'), tempo, ctx.idas.get(tid, 0)))
    return linhas


# Texto do resumo final.
def resumo(ctx):
    estado = ctx.estado
    placar = estado.placar_final or ctx.cliente.placar or {}
    linhas = ['', '=== Árvore da tarefa (issue 07) ===',
              f'Fim: {estado.motivo_fim}; concluídas {sorted(estado.concluidas)}',
              f'{"Tarefa":<7} {"Estação":<8} {"Tempo":>7}  Idas']
    for tid, estacao, tempo, idas in historico(ctx):
        linhas.append(f'{tid:<7} {estacao:<8} {tempo:>5.0f} s  {idas}')
    linhas.append(f'Recusas: {len(estado.rejeicoes)} '
                  f'({", ".join(e.get("reason", e["event"]) for e in estado.rejeicoes) or "-"})')
    linhas.append(f'Placar: {placar.get("total")} de {placar.get("maximum")} '
                  f'em {placar.get("elapsed_sec")} s')
    for nome, valor in (placar.get('components') or {}).items():
        linhas.append(f'  {nome}: {valor}')
    return '\n'.join(linhas)


# Nó que monta a árvore e a "ticka" num timer até a prova terminar.
class NoArvore(Node):

    def __init__(self):
        super().__init__('arvore_tarefa')
        from .cliente_avaliador import ClienteAvaliador
        from .conferir_mapa import carregar_mapa
        from .navegador import NavegadorNav2, NavegadorTeleporte
        navegacao = self.declare_parameter('navegacao', 'nav2').value
        robot_name = self.declare_parameter('robot_name', 'my_robot').value
        padrao = os.path.join(get_package_share_directory('projeto_final'),
                              'maps', 'galpao_nav.yaml')
        mapa = carregar_mapa(self.declare_parameter('mapa', padrao).value)
        iniciar = bool(self.declare_parameter('iniciar_prova', True).value)
        tempo_max = float(self.declare_parameter('tempo_max_estacao', 120.0).value)
        periodo = float(self.declare_parameter('periodo', 0.1).value)
        self.mostrar = bool(self.declare_parameter('mostrar_arvore', False).value)
        if navegacao == 'teleporte':
            nav = NavegadorTeleporte(self, robot_name)
        elif navegacao == 'nav2':
            nav = NavegadorNav2(self, mapa)
        else:
            raise ValueError(f'navegacao deve ser nav2 ou teleporte, não {navegacao!r}')
        self.ctx = Contexto(ClienteAvaliador(self), nav, mapa,
                            lambda: self.get_clock().now().nanoseconds * 1e-9,
                            self.get_logger(), tempo_max, iniciar)
        self.arvore = py_trees.trees.BehaviourTree(criar_arvore(self.ctx))
        self.get_logger().info(f'Navegação: {navegacao}. Árvore:\n'
                               + py_trees.display.unicode_tree(self.arvore.root))
        self.terminou = False
        self.create_timer(periodo, self._tick)

    def _tick(self):
        if self.terminou:
            return
        self.arvore.tick()
        if self.mostrar:
            print(py_trees.display.unicode_tree(self.arvore.root, show_status=True))
        if self.ctx.estado.finalizada:
            self.terminou = True
            # Só para o robô: depois do FINISHED a nota está fechada, e um objetivo novo
            # (ex.: o refúgio) ficaria vivo no Nav2 depois que este nó sai.
            self.ctx.nav.cancelar()
            print(resumo(self.ctx), flush=True)


def main(args=None):
    rclpy.init(args=args)
    no = NoArvore()
    codigo = 1
    try:
        while rclpy.ok() and not no.terminou:
            rclpy.spin_once(no, timeout_sec=0.1)
        codigo = 0 if str(no.ctx.estado.motivo_fim).startswith('COMPLETED') else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        no.ctx.nav.cancelar()
    finally:
        no.destroy_node()
        rclpy.try_shutdown()
    sys.exit(codigo)


if __name__ == '__main__':
    main()
