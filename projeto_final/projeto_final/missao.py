# Missão do avaliador (issues 06 e 07): a parte que não depende do ROS.
#
# - Comandos de /challenge04/commands, em JSON, como o README do professor mostra.
# - Plano: a ordem das tarefas com o menor caminho (distância em linha reta entre
#   estações, como o avaliador mede a "eficiência da sequência") que respeita as
#   dependências (DELIVER depois do PICK do mesmo item).
# - EstadoProva: o que sabemos do avaliador, montado só com os eventos de
#   /challenge04/events. Guarda todos os eventos numerados, para quem manda um
#   comando esperar a resposta que veio DEPOIS dele (ver eventos_desde).
#
# Tudo aqui é Python puro, para os testes rodarem sem ROS e sem simulador.

import json
import math

# Eventos que recusam algo que mandamos. O avaliador não responde a todo comando
# com um evento de "ok", mas sempre avisa quando recusa.
REJEICOES = {
    'COMMAND_REJECTED', 'NAVIGATION_REJECTED', 'TASK_REJECTED', 'PLAN_INVALID',
    'PLAN_REJECTED', 'PLAN_AUTO_FAILED', 'REPLAN_ACK_REJECTED',
}


# ---------------- Comandos ----------------

# Monta o JSON de um comando para /challenge04/commands.
def comando(acao, **campos):
    return json.dumps(dict(action=acao, **campos), ensure_ascii=False)


# Pede ao avaliador que acompanhe a chegada a uma estação (não move o robô).
def navigate(estacao):
    return comando('navigate', station=estacao)


# Registra a operação da tarefa (o tipo vem da própria tarefa: PICK, DELIVER ou INSPECT).
def complete(tarefa):
    return comando('complete', task_id=tarefa)


# Envia a ordem das tarefas pendentes (modo require_plan_submission: true).
def submit_plan(ordem):
    return comando('submit_plan', task_order=list(ordem))


# Confirma o replanejamento depois do evento dinâmico.
def replan_ack(motivo):
    return comando('replan_ack', reason=motivo)


# ---------------- Plano ----------------

# Tarefas ainda não concluídas.
def pendentes(tarefas, concluidas):
    return [t for t in tarefas if t['id'] not in concluidas]


# Tarefas pendentes cujas dependências já foram concluídas e cuja estação não está
# bloqueada.
def liberadas(tarefas, concluidas, bloqueadas=()):
    return [t for t in pendentes(tarefas, concluidas)
            if set(t.get('depends_on', [])) <= set(concluidas)
            and t['station'] not in bloqueadas]


# Comprimento do caminho em linha reta de "inicio" passando pelas estações das tarefas.
def comprimento(ordem, tarefas, estacoes, inicio):
    por_id = {t['id']: t for t in tarefas}
    total, (x, y) = 0.0, inicio
    for tid in ordem:
        e = estacoes[por_id[tid]['station']]
        total += math.hypot(e['x'] - x, e['y'] - y)
        x, y = e['x'], e['y']
    return total


# Ordem das tarefas pendentes com o menor caminho saindo de "inicio" (x, y), sem
# fazer uma tarefa antes das dependências dela. Programação dinâmica sobre os
# subconjuntos (com 7 tarefas são 128): o mesmo cálculo que o avaliador usa para
# a ordem de referência. Empate: menor id primeiro, para o plano ser repetível.
# Devolve [] se não houver ordem possível (dependência que nunca é cumprida).
def ordem_otima(tarefas, estacoes, inicio, concluidas=()):
    concluidas = set(concluidas)
    falta = [t for t in tarefas if t['id'] not in concluidas]
    if not falta:
        return []
    ids = sorted(t['id'] for t in falta)
    por_id = {t['id']: t for t in falta}
    ponto = {tid: (estacoes[por_id[tid]['station']]['x'],
                   estacoes[por_id[tid]['station']]['y']) for tid in ids}
    memoria = {}

    # Menor (custo, ordem) para fazer "restantes" saindo do ponto da tarefa "ultima".
    def resolver(restantes, ultima):
        chave = (restantes, ultima)
        if chave in memoria:
            return memoria[chave]
        if not restantes:
            return 0.0, []
        x, y = inicio if ultima is None else ponto[ultima]
        feitas = concluidas | (set(ids) - set(restantes))
        melhor = (math.inf, [])
        for tid in sorted(restantes):
            if not set(por_id[tid].get('depends_on', [])) <= feitas:
                continue
            custo, resto = resolver(restantes - {tid}, tid)
            custo += math.hypot(ponto[tid][0] - x, ponto[tid][1] - y)
            if custo < melhor[0] - 1e-9:
                melhor = (custo, [tid] + resto)
        memoria[chave] = melhor
        return melhor

    custo, ordem = resolver(frozenset(ids), None)
    return ordem if math.isfinite(custo) and len(ordem) == len(ids) else []


# Próxima tarefa a fazer: a primeira da ordem que está liberada. None se nenhuma.
def proxima_tarefa(ordem, tarefas, concluidas, bloqueadas=()):
    livres = {t['id']: t for t in liberadas(tarefas, concluidas, bloqueadas)}
    for tid in ordem:
        if tid in livres:
            return livres[tid]
    return None


# ---------------- Estado da prova ----------------

# Espelho do avaliador montado com os eventos. Não substitui o avaliador: serve
# para a árvore decidir o que fazer e para esperar a resposta de um comando.
class EstadoProva:

    def __init__(self):
        self.eventos = []          # [(número, evento)], em ordem de chegada
        self.contador = 0
        self.iniciada = False
        self.finalizada = False
        self.motivo_fim = None
        self.placar_final = None
        self.alvo = None           # estação do último navigate aceito
        self.chegou = False        # ARRIVED recebido para o alvo
        self.distancia_chegada = None
        self.concluidas = set()
        self.carregando = set()    # itens coletados e ainda não entregues
        self.bloqueadas = set()
        self.dinamico = None       # evento DYNAMIC_CHANGE, quando acontece
        self.replanejado = False   # já tratamos o evento dinâmico
        self.rejeicoes = []        # eventos de recusa, para o resumo

    # Esquece o alvo (o avaliador zera o alvo quando a próxima tarefa é em outra estação).
    def esquecer_alvo(self):
        self.alvo, self.chegou, self.distancia_chegada = None, False, None

    # Diz se o avaliador já marcou a chegada à estação.
    def chegou_em(self, estacao):
        return self.alvo == estacao and self.chegou

    # Aplica um evento (dict) e devolve o número dele.
    def aplicar(self, evento):
        self.contador += 1
        self.eventos.append((self.contador, evento))
        tipo = evento.get('event')
        if tipo == 'STARTED':
            self.iniciada = True
        elif tipo == 'RESET':
            numero, eventos = self.contador, self.eventos
            self.__init__()
            self.contador, self.eventos = numero, eventos
        elif tipo == 'NAVIGATION_REQUESTED':
            self.alvo, self.chegou, self.distancia_chegada = evento.get('station'), False, None
        elif tipo == 'ARRIVED':
            # Com o plano automático, o avaliador já escolhe o alvo e pode marcar a
            # chegada antes do navigate: o ARRIVED também diz qual é o alvo.
            self.alvo, self.chegou = evento.get('station'), True
            self.distancia_chegada = evento.get('distance_m')
        elif tipo == 'TASK_COMPLETED':
            self.concluidas.add(evento.get('task_id'))
            item = evento.get('item')
            if evento.get('type') == 'PICK' and item:
                self.carregando.add(item)
            elif evento.get('type') == 'DELIVER':
                self.carregando.discard(item)
        elif tipo == 'TASK_REJECTED':
            if evento.get('reason') == 'already_completed':
                self.concluidas.add(evento.get('task_id'))
            elif evento.get('reason') in ('robot_not_arrived', 'wrong_task_for_current_station'):
                # Nosso espelho estava errado: a chegada precisa ser refeita.
                self.esquecer_alvo()
        elif tipo == 'NAVIGATION_REJECTED' and evento.get('reason') == 'station_blocked':
            self.bloqueadas.add(evento.get('station'))
        elif tipo == 'DYNAMIC_CHANGE':
            self.dinamico = evento
            self.replanejado = False
            if evento.get('blocked_station'):
                self.bloqueadas.add(evento['blocked_station'])
                if self.alvo == evento['blocked_station']:
                    self.esquecer_alvo()
        elif tipo == 'FINISHED':
            self.finalizada = True
            self.motivo_fim = evento.get('reason')
            self.placar_final = evento.get('score')
        if tipo in REJEICOES:
            self.rejeicoes.append(evento)
        return self.contador

    # Eventos que chegaram depois do número "desde", dos tipos pedidos (todos se vazio).
    def eventos_desde(self, desde, *tipos):
        return [e for n, e in self.eventos if n > desde and (not tipos or e.get('event') in tipos)]

    # Primeiro evento depois de "desde" dos tipos pedidos que passa no filtro, ou None.
    def resposta(self, desde, tipos, filtro=None):
        for evento in self.eventos_desde(desde, *tipos):
            if filtro is None or filtro(evento):
                return evento
        return None


# Uma linha legível para cada evento, para o log.
def descrever(evento):
    tipo = evento.get('event', '?')
    extra = {k: v for k, v in evento.items()
             if k not in ('event', 'stamp_wall_sec', 'score', 'scenario')}
    if tipo == 'FINISHED' and evento.get('score'):
        extra['total'] = evento['score'].get('total')
        extra['maximum'] = evento['score'].get('maximum')
    return f'{tipo} {json.dumps(extra, ensure_ascii=False)}' if extra else tipo
