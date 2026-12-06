# Habilidades da árvore de comportamentos da tarefa (issue 07).
#
# A árvore fica no BehaviorTree.CPP (pacote projeto_final_bt: arvores/arvore_tarefa.xml,
# executada pelo nó C++ arvore_bt), a biblioteca do Nav2 e do Groot. Este nó faz o
# que cada folha da árvore pede:
# - ação /tarefa/habilidade (projeto_final_bt/action/Habilidade): o objetivo diz o
#   nome da habilidade ("pedir_navegacao", "ir_ate_estacao" ...); ela roda até dar
#   certo ou falhar. Se a árvore a interrompe, o objetivo é cancelado e a
#   habilidade para (cancela o Nav2, se for o caso).
# - serviço /tarefa/condicao (projeto_final_bt/srv/Condicao): "prova_terminada",
#   "plano_em_dia" e "ja_chegou", respondidas na hora.
#
# Escolhas:
# - As habilidades são as folhas da versão em py_trees (arvore_tarefa.py), sem o
#   py_trees: initialise() quando começam, update() a cada passo ('RUNNING',
#   'SUCCESS' ou 'FAILURE') e terminate() quando acabam ou são interrompidas.
#   Enquanto a versão em py_trees existir como reserva, as duas devem mudar juntas.
# - Uma habilidade por vez: um objetivo novo interrompe o anterior (é o que a
#   árvore faz quando o evento dinâmico interrompe a tarefa).
# - Tudo o que mexe no estado (passo das habilidades, condições e eventos do
#   avaliador) roda nos callbacks do mesmo grupo do nó, um de cada vez.
# - Usa o cliente do avaliador (issue 06), o plano ótimo (missao.py), o Nav2, as
#   faixas e o refúgio (navegador.py, issues 04 e 05).
#
# Uso (ver README, "Árvore de comportamentos da tarefa (issue 07)"):
#   ros2 launch projeto_final tarefa_bt.launch.py

import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future

from . import missao as m
from .aproximacao import FOLGA_FAIXA, ponto_de_aproximacao

SUCCESS, FAILURE, RUNNING, INVALID = 'SUCCESS', 'FAILURE', 'RUNNING', 'INVALID'

# Iguais aos da versão em py_trees (arvore_tarefa.py) e do testar_estacoes (issue 05).
ESPERA_ARRIVED = 3.0         # quanto esperar o ARRIVED depois de o robô chegar (s)
ESPERA_RESPOSTA = 3.0        # quanto esperar a resposta de um comando (s)
PAUSA_NOVA_TENTATIVA = 2.0   # espera antes de uma nova tentativa (s)
CHEGADA_FALSA = 0.50
PARADO_FAIXA = 3.0
TEMPO_FAIXA = 8.0
RAIO_ESTACAO_NA_FAIXA = 0.35
TEMPO_REFUGIO = 20.0


# Estado compartilhado pelas habilidades.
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


# ---------------- Condições ----------------

# As condições da árvore: nome -> função(ctx) que diz se é verdadeira.
CONDICOES = {
    'prova_terminada': lambda ctx: ctx.estado.finalizada,
    'plano_em_dia': lambda ctx: ctx.fase_planejada == ctx.fase(),
    'ja_chegou': lambda ctx: (ctx.tarefa is not None
                              and ctx.estado.chegou_em(ctx.tarefa['station'])),
}


# ---------------- Habilidades ----------------

# Base: guarda o contexto e o nome (para o log).
class Habilidade:

    nome = 'habilidade'

    def __init__(self, ctx):
        self.ctx = ctx

    def initialise(self):
        pass

    def update(self):
        raise NotImplementedError

    def terminate(self, novo):
        pass


# Espera algo ficar pronto (RUNNING até lá).
class Esperar(Habilidade):

    def __init__(self, ctx, nome, funcao, aviso):
        super().__init__(ctx)
        self.nome, self.funcao, self.aviso = nome, funcao, aviso
        self.ultimo = None

    def update(self):
        if self.funcao():
            return SUCCESS
        agora = self.ctx.agora()
        if self.ultimo is None or agora - self.ultimo > 10.0:
            self.ctx.log.info(self.aviso)
            self.ultimo = agora
        return RUNNING


# Comando ao avaliador com espera da resposta (um dos eventos "tipos"). Reenvia
# se ela não vier em ESPERA_RESPOSTA. Subclasses dizem o que mandar e o que fazer
# com a resposta.
class Comando(Habilidade):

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
                self.ctx.log.warning(f'{self.nome}: o avaliador não respondeu.')
                return FAILURE
            self.marca, self.desde = self.enviar(), self.ctx.agora()
            self.envios += 1
        return RUNNING


# Chama o /challenge04/start (ou espera alguém de fora chamar) até a prova começar.
class IniciarProva(Habilidade):

    nome = 'iniciar_prova'

    def initialise(self):
        self.futuro = None
        self.proxima = 0.0

    def update(self):
        estado = self.ctx.estado
        if estado.finalizada:
            return FAILURE
        if estado.iniciada:
            return SUCCESS
        if not self.ctx.iniciar_prova:
            return RUNNING   # alguém de fora chama /challenge04/start
        if self.futuro is None and self.ctx.agora() >= self.proxima:
            self.futuro = self.ctx.cliente.pedir('start')
        if self.futuro is not None and self.futuro.done():
            ok, texto = self.ctx.cliente.ler_resposta(self.futuro)
            self.futuro = None
            if ok:
                self.ctx.log.info(f'start: {texto}')
                estado.iniciada = True   # já iniciada antes não gera STARTED de novo
                return SUCCESS
            self.ctx.log.warning(f'start recusado: {texto}')
            self.proxima = self.ctx.agora() + 2.0
        return RUNNING


# Consulta as tarefas (get_task), para planejar com a missão atualizada.
class ConsultarTarefas(Habilidade):

    nome = 'consultar_tarefas'

    def initialise(self):
        self.futuro = self.ctx.cliente.pedir('get_task')

    def update(self):
        if not self.futuro.done():
            return RUNNING
        ok, dados = self.ctx.cliente.ler_resposta(self.futuro)
        if not ok or not isinstance(dados, dict):
            self.ctx.log.warning(f'get_task falhou: {dados}')
            return FAILURE
        return SUCCESS


# Envia o plano: a ordem ótima das tarefas pendentes (modo da equipe) ou a do avaliador.
class EnviarPlano(Comando):

    nome = 'enviar_plano'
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
            return SUCCESS
        return super().update()

    def resposta(self, evento):
        self.ctx.ordem = list(self.ordem)
        if evento['event'] == 'PLAN_ACCEPTED':
            self.ctx.log.info(f'Plano ({evento.get("phase")}) aceito: {self.ordem}, '
                              f'eficiência {evento.get("route_efficiency_ratio")}.')
        else:
            # Não deveria acontecer (o plano cobre as pendentes e respeita as
            # dependências). Segue com ele: reenviar a cada tick travaria a missão.
            self.ctx.log.error(f'Plano recusado: {m.descrever(evento)}')
        return SUCCESS


# Confirma o replanejamento (replan_ack) depois do evento dinâmico.
class ConfirmarReplanejamento(Comando):

    nome = 'confirmar_replanejamento'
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
        return SUCCESS


# Escolhe a próxima tarefa liberada do plano; sem nenhuma, espera fora das faixas.
class EscolherTarefa(Habilidade):

    nome = 'escolher_tarefa'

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
                ctx.log.info(f'Tarefa {tarefa["id"]}: {tarefa["type"]} '
                             f'{tarefa.get("item") or ""} em {tarefa["station"]}.')
            ctx.tarefa = tarefa
            ctx.tentativa = 0
            return SUCCESS
        if m.pendentes(cliente.tarefas(), cliente.concluidas()):
            # Há tarefa pendente fora do plano (missão mudou): refaz o plano.
            if ctx.fase_planejada is not None:
                ctx.log.warning('Plano sem tarefa liberada; refazendo.')
                ctx.fase_planejada = None
            return RUNNING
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
        return RUNNING

    def terminate(self, novo):
        if self.refugio and novo == INVALID:
            self.ctx.nav.cancelar()


# Pede ao avaliador para acompanhar a chegada à estação da tarefa (navigate).
class PedirNavegacao(Comando):

    nome = 'pedir_navegacao'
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
            return FAILURE
        return super().update()

    def resposta(self, evento):
        if evento['event'] == 'NAVIGATION_REQUESTED':
            # Rodada nova de chegada: zera as tentativas e o prazo da estação.
            self.ctx.tentativa = 0
            self.ctx.inicio_tarefa = self.ctx.agora()
            return SUCCESS
        # Modo automático com outra estação esperada, ou estação bloqueada: o plano
        # que temos está velho.
        self.ctx.fase_planejada = None
        return FAILURE


# Antes de uma nova tentativa: sai da faixa de obstáculos (refúgio) e espera um pouco.
class PrepararNovaTentativa(Habilidade):

    nome = 'preparar_nova_tentativa'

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
                return RUNNING
            self.ctx.nav.cancelar()
            self.etapa, self.desde = 'pausa', agora
        if self.etapa == 'pausa' and agora - self.desde < PAUSA_NOVA_TENTATIVA:
            return RUNNING
        return SUCCESS

    def terminate(self, novo):
        if novo == INVALID and self.etapa == 'refugio':
            self.ctx.nav.cancelar()


# Leva o robô à estação (ponto de aproximação ou exato) e trata as falhas do navegador.
class IrAteEstacao(Habilidade):

    def __init__(self, ctx, exato=False):
        super().__init__(ctx)
        self.exato = exato
        self.nome = 'ir_ate_estacao_exato' if exato else 'ir_ate_estacao'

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
            return FAILURE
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
            return SUCCESS
        if agora - ctx.inicio_tarefa > ctx.tempo_max_estacao:
            ctx.log.warning(f'{self.estacao}: tempo esgotado ({ctx.tempo_max_estacao:.0f} s).')
            return FAILURE
        pose = ctx.nav.pose()
        if pose is not None and self._parado_na_faixa(pose, agora):
            ctx.log.warning(f'{self.estacao}: parado ou demorando numa faixa; cancelando.')
            return FAILURE
        situacao = ctx.nav.estado()
        if situacao == 'indo':
            return RUNNING
        if situacao == 'chegou':
            if pose is not None:
                longe = math.hypot(pose[0] - self.alvo[0], pose[1] - self.alvo[1])
                if longe > CHEGADA_FALSA:
                    ctx.log.warning(f'{self.estacao}: "chegou" a {longe:.2f} m do objetivo; '
                                    'conta como falha.')
                    return FAILURE
            return SUCCESS
        ctx.log.warning(f'{self.estacao}: navegação falhou (tentativa {ctx.tentativa}).')
        return FAILURE

    # Numa faixa sem sair de um raio de 0,25 m por PARADO_FAIXA s, ou TEMPO_FAIXA s seguidos.
    def _parado_na_faixa(self, pose, agora):
        dentro = self.ctx.nav.na_faixa(*pose, 0.15)
        self.entrou = (self.entrou if self.entrou is not None else agora) if dentro else None
        if self.ancora is None or math.hypot(pose[0] - self.ancora[0],
                                             pose[1] - self.ancora[1]) > 0.25:
            self.ancora, self.desde = pose, agora
        return dentro and (agora - self.desde > PARADO_FAIXA or agora - self.entrou > TEMPO_FAIXA)

    def terminate(self, novo):
        if novo in (FAILURE, INVALID):
            self.ctx.nav.cancelar()


# Espera o ARRIVED do avaliador depois de o robô chegar (até ESPERA_ARRIVED s).
class EsperarChegada(Habilidade):

    nome = 'esperar_chegada'

    def initialise(self):
        self.desde = self.ctx.agora()

    def update(self):
        estacao = self.ctx.tarefa['station']
        if self.ctx.estado.chegou_em(estacao):
            return SUCCESS
        if self.ctx.agora() - self.desde > ESPERA_ARRIVED:
            self.ctx.log.warning(f'{estacao}: robô parou, mas o avaliador não mandou ARRIVED.')
            return FAILURE
        return RUNNING


# Conclui a tarefa (complete) e espera o TASK_COMPLETED.
class Concluir(Comando):

    nome = 'concluir'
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
            return FAILURE
        ctx.log.info(f'{tid} concluída ({self.tarefa["type"]} em {self.tarefa["station"]}).')
        # O avaliador só mantém o ARRIVED se a próxima tarefa for na mesma estação.
        proxima = m.proxima_tarefa(ctx.ordem, cliente.tarefas(), cliente.concluidas(),
                                   cliente.bloqueadas())
        if proxima is None or proxima['station'] != self.tarefa['station']:
            ctx.estado.esquecer_alvo()
        ctx.tarefa = None
        return SUCCESS


# As habilidades da árvore: nome (o do XML, em minúsculas) -> como criar uma nova.
def fabricas(ctx):
    return {
        'esperar_missao': lambda: Esperar(
            ctx, 'esperar_missao',
            lambda: ctx.cliente.pronto() and ctx.cliente.missao is not None and ctx.agora() > 0.0,
            'Esperando o avaliador e a missão ...'),
        'esperar_navegacao': lambda: Esperar(
            ctx, 'esperar_navegacao', ctx.nav.pronto,
            'Esperando a navegação (Nav2 ativo e pose do EKF) ...'),
        'iniciar_prova': lambda: IniciarProva(ctx),
        'consultar_tarefas': lambda: ConsultarTarefas(ctx),
        'enviar_plano': lambda: EnviarPlano(ctx),
        'confirmar_replanejamento': lambda: ConfirmarReplanejamento(ctx),
        'escolher_tarefa': lambda: EscolherTarefa(ctx),
        'pedir_navegacao': lambda: PedirNavegacao(ctx),
        'preparar_nova_tentativa': lambda: PrepararNovaTentativa(ctx),
        'ir_ate_estacao': lambda: IrAteEstacao(ctx),
        'ir_ate_estacao_exato': lambda: IrAteEstacao(ctx, exato=True),
        'esperar_chegada': lambda: EsperarChegada(ctx),
        'concluir': lambda: Concluir(ctx),
    }


# ---------------- Resumo ----------------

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
    linhas = ['', '=== Árvore da tarefa (issue 07, BehaviorTree.CPP) ===',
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


# ---------------- Nó ----------------

# Serve as habilidades (ação) e as condições (serviço) para a árvore do arvore_bt.
class ServidorHabilidades(Node):

    def __init__(self):
        super().__init__('habilidades_tarefa')
        from projeto_final_bt.action import Habilidade as AcaoHabilidade
        from projeto_final_bt.srv import Condicao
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
        periodo = float(self.declare_parameter('periodo', 0.05).value)
        if navegacao == 'teleporte':
            nav = NavegadorTeleporte(self, robot_name)
        elif navegacao == 'nav2':
            nav = NavegadorNav2(self, mapa)
        else:
            raise ValueError(f'navegacao deve ser nav2 ou teleporte, não {navegacao!r}')
        self.ctx = Contexto(ClienteAvaliador(self), nav, mapa,
                            lambda: self.get_clock().now().nanoseconds * 1e-9,
                            self.get_logger(), tempo_max, iniciar)
        self.fabricas = fabricas(self.ctx)
        self.AcaoHabilidade = AcaoHabilidade
        self.fila = []       # objetivos recebidos, ainda não começados: [(goal_handle, futuro)]
        self.ativa = None    # habilidade rodando: dict com goal_handle, futuro, habilidade
        self.terminou = False
        self.fim_em = None
        self.servidor = ActionServer(self, AcaoHabilidade, '/tarefa/habilidade', self._executar,
                                     goal_callback=self._aceitar,
                                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_service(Condicao, '/tarefa/condicao', self._condicao)
        self.create_timer(periodo, self._passo)
        self.get_logger().info(f'Habilidades prontas (navegação: {navegacao}). '
                               'Esperando a árvore (arvore_bt) ...')

    # Aceita só habilidades conhecidas.
    def _aceitar(self, pedido):
        if pedido.nome in self.fabricas:
            return GoalResponse.ACCEPT
        self.get_logger().error(f'Habilidade desconhecida: {pedido.nome!r}')
        return GoalResponse.REJECT

    # Recebe o objetivo e espera o _passo terminá-lo (não mexe no estado aqui).
    async def _executar(self, goal_handle):
        futuro = Future()
        self.fila.append((goal_handle, futuro))
        situacao = await futuro
        resultado = self.AcaoHabilidade.Result()
        resultado.sucesso = situacao == SUCCESS
        resultado.detalhe = situacao
        if situacao == 'CANCELADA' and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif situacao == SUCCESS:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return resultado

    def _condicao(self, pedido, resposta):
        funcao = CONDICOES.get(pedido.nome)
        if funcao is None:
            self.get_logger().error(f'Condição desconhecida: {pedido.nome!r}')
            resposta.verdadeira = False
        else:
            resposta.verdadeira = bool(funcao(self.ctx))
        return resposta

    # Termina a habilidade ativa: chama terminate() e devolve o resultado à árvore.
    def _encerrar(self, situacao, novo):
        ativa, self.ativa = self.ativa, None
        ativa['habilidade'].terminate(novo)
        ativa['futuro'].set_result(situacao)

    # Começa os objetivos novos e avança a habilidade ativa.
    def _passo(self):
        if self.fila:
            novos, self.fila = self.fila, []
            # Só o mais recente vale; os outros já foram substituídos pela árvore.
            for goal_handle, futuro in novos[:-1]:
                futuro.set_result('SUBSTITUIDA')
            goal_handle, futuro = novos[-1]
            if self.ativa is not None:
                self._encerrar('SUBSTITUIDA', INVALID)
            if goal_handle.is_cancel_requested:
                futuro.set_result('CANCELADA')
            else:
                habilidade = self.fabricas[goal_handle.request.nome]()
                habilidade.initialise()
                self.ativa = {'goal_handle': goal_handle, 'futuro': futuro,
                              'habilidade': habilidade}
        if self.ativa is not None:
            if self.ativa['goal_handle'].is_cancel_requested:
                self._encerrar('CANCELADA', INVALID)
            else:
                situacao = self.ativa['habilidade'].update()
                if situacao in (SUCCESS, FAILURE):
                    self._encerrar(situacao, situacao)
        self._conferir_fim()

    # No fim da prova: para o robô, mostra o resumo e sai pouco depois (a árvore
    # ainda pergunta "Prova terminada?" para chegar ao fim dela).
    def _conferir_fim(self):
        if not self.ctx.estado.finalizada:
            return
        agora = time.monotonic()
        if self.fim_em is None:
            self.fim_em = agora
            # Só para o robô: depois do FINISHED a nota está fechada, e um objetivo novo
            # (ex.: o refúgio) ficaria vivo no Nav2 depois que este nó sai.
            self.ctx.nav.cancelar()
            print(resumo(self.ctx), flush=True)
        elif agora - self.fim_em > 2.0:
            self.terminou = True


def main(args=None):
    rclpy.init(args=args)
    no = ServidorHabilidades()
    codigo = 1
    try:
        while rclpy.ok() and not no.terminou:
            rclpy.spin_once(no, timeout_sec=0.1)
        codigo = 0 if str(no.ctx.estado.motivo_fim).startswith('COMPLETED') else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        no.ctx.nav.cancelar()
    finally:
        # Um segundo Ctrl+C (o launch repassa o sinal) pode chegar no meio do encerramento.
        try:
            no.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass
    sys.exit(codigo)


if __name__ == '__main__':
    main()
