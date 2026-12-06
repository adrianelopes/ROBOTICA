# Issue 06: cliente do avaliador.
#
# Parte 1 roda sem ROS (plano, estado da prova e comandos). Parte 2 sobe o
# avaliador do professor em outro processo, com o Gazebo de mentira
# (gazebo_falso.py), e roda o teste do protocolo (cliente_avaliador) inteiro.

from itertools import permutations
import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from projeto_final import missao as m  # noqa: E402

ESTACOES = {
    'HOME': {'x': 0.0, 'y': 0.0}, 'RACK_A': {'x': -3.9, 'y': -0.96},
    'RACK_B': {'x': 3.25, 'y': -1.24}, 'RACK_D': {'x': 3.25, 'y': -8.665},
    'PACK_A': {'x': 0.0, 'y': -3.0}, 'PACK_B': {'x': 1.5, 'y': -7.6},
    'AUDIT': {'x': 0.8, 'y': -0.8},
}
TAREFAS = [
    {'id': 'T1', 'type': 'PICK', 'item': 'SKU-A', 'station': 'RACK_A', 'depends_on': []},
    {'id': 'T2', 'type': 'DELIVER', 'item': 'SKU-A', 'station': 'PACK_A', 'depends_on': ['T1']},
    {'id': 'T3', 'type': 'PICK', 'item': 'SKU-B', 'station': 'RACK_B', 'depends_on': []},
    {'id': 'T4', 'type': 'DELIVER', 'item': 'SKU-B', 'station': 'PACK_A', 'depends_on': ['T3']},
    {'id': 'T5', 'type': 'INSPECT', 'item': None, 'station': 'AUDIT', 'depends_on': []},
]
DINAMICAS = [
    {'id': 'T6', 'type': 'PICK', 'item': 'SKU-C', 'station': 'RACK_D', 'depends_on': []},
    {'id': 'T7', 'type': 'DELIVER', 'item': 'SKU-C', 'station': 'PACK_B', 'depends_on': ['T6']},
]


# Menor caminho por força bruta (todas as permutações válidas).
def _melhor_por_forca_bruta(tarefas, inicio, concluidas=()):
    falta = [t['id'] for t in tarefas if t['id'] not in concluidas]
    por_id = {t['id']: t for t in tarefas}
    melhor = math.inf
    for ordem in permutations(falta):
        feitas, ok = set(concluidas), True
        for tid in ordem:
            if not set(por_id[tid]['depends_on']) <= feitas:
                ok = False
                break
            feitas.add(tid)
        if ok:
            melhor = min(melhor, m.comprimento(ordem, tarefas, ESTACOES, inicio))
    return melhor


# ---------------- Parte 1: sem ROS ----------------

# Os comandos saem no formato do README do professor.
def test_comandos_json():
    assert json.loads(m.navigate('RACK_A')) == {'action': 'navigate', 'station': 'RACK_A'}
    assert json.loads(m.complete('T1')) == {'action': 'complete', 'task_id': 'T1'}
    assert json.loads(m.submit_plan(('T1', 'T3'))) == {'action': 'submit_plan',
                                                       'task_order': ['T1', 'T3']}
    assert json.loads(m.replan_ack('x')) == {'action': 'replan_ack', 'reason': 'x'}


# O plano respeita as dependências e é o menor caminho, como a referência do avaliador.
def test_ordem_otima_menor_caminho_com_dependencias():
    ordem = m.ordem_otima(TAREFAS, ESTACOES, (0.0, 0.0))
    assert sorted(ordem) == ['T1', 'T2', 'T3', 'T4', 'T5']
    assert ordem.index('T1') < ordem.index('T2') and ordem.index('T3') < ordem.index('T4')
    custo = m.comprimento(ordem, TAREFAS, ESTACOES, (0.0, 0.0))
    assert custo == pytest.approx(_melhor_por_forca_bruta(TAREFAS, (0.0, 0.0)))


# Depois do evento: entregas pendentes redirecionadas, T6/T7 e parte já concluída.
def test_ordem_otima_no_replanejamento():
    tarefas = [dict(t) for t in TAREFAS] + DINAMICAS
    for t in tarefas:
        if t['id'] in ('T2', 'T4'):
            t['station'] = 'PACK_B'
    feitas = {'T5', 'T3'}
    inicio = (3.0, -1.2)
    ordem = m.ordem_otima(tarefas, ESTACOES, inicio, feitas)
    assert sorted(ordem) == ['T1', 'T2', 'T4', 'T6', 'T7']
    custo = m.comprimento(ordem, tarefas, ESTACOES, inicio)
    assert custo == pytest.approx(_melhor_por_forca_bruta(tarefas, inicio, feitas))
    # Dependência impossível (T2 sem T1 na missão): não há plano.
    assert m.ordem_otima([TAREFAS[1]], ESTACOES, (0, 0)) == []


# Próxima tarefa: a primeira da ordem liberada e fora de estação bloqueada.
def test_proxima_tarefa():
    ordem = ['T5', 'T1', 'T2', 'T3', 'T4']
    assert m.proxima_tarefa(ordem, TAREFAS, set())['id'] == 'T5'
    assert m.proxima_tarefa(['T2', 'T1'], TAREFAS, set())['id'] == 'T1'
    assert m.proxima_tarefa(ordem, TAREFAS, {'T5', 'T1'}, {'PACK_A'})['id'] == 'T3'
    assert m.proxima_tarefa(ordem, TAREFAS, {'T1', 'T2', 'T3', 'T4', 'T5'}) is None


# O estado acompanha a prova pelos eventos, incluindo as recusas.
def test_estado_da_prova_pelos_eventos():
    e = m.EstadoProva()
    e.aplicar({'event': 'STARTED'})
    marca = e.contador
    e.aplicar({'event': 'NAVIGATION_REQUESTED', 'station': 'RACK_A'})
    assert e.alvo == 'RACK_A' and not e.chegou_em('RACK_A')
    e.aplicar({'event': 'ARRIVED', 'station': 'RACK_A', 'distance_m': 0.3})
    assert e.chegou_em('RACK_A')
    e.aplicar({'event': 'TASK_COMPLETED', 'task_id': 'T1', 'type': 'PICK', 'item': 'SKU-A'})
    assert e.concluidas == {'T1'} and e.carregando == {'SKU-A'}
    # A resposta de um comando é procurada só depois da marca.
    assert e.resposta(marca, ('ARRIVED',))['station'] == 'RACK_A'
    assert e.resposta(e.contador, ('ARRIVED',)) is None
    # Recusa de complete por falta de chegada: o espelho esquece o alvo.
    e.aplicar({'event': 'TASK_REJECTED', 'task_id': 'T2', 'reason': 'robot_not_arrived'})
    assert e.alvo is None and len(e.rejeicoes) == 1
    e.aplicar({'event': 'NAVIGATION_REQUESTED', 'station': 'PACK_A'})
    e.aplicar({'event': 'DYNAMIC_CHANGE', 'blocked_station': 'PACK_A', 'added_tasks': ['T6']})
    assert e.dinamico and not e.replanejado and 'PACK_A' in e.bloqueadas and e.alvo is None
    e.aplicar({'event': 'NAVIGATION_REJECTED', 'reason': 'station_blocked', 'station': 'X'})
    assert 'X' in e.bloqueadas and len(e.rejeicoes) == 2
    e.aplicar({'event': 'FINISHED', 'reason': 'COMPLETED', 'score': {'total': 20}})
    assert e.finalizada and e.placar_final == {'total': 20}
    assert 'FINISHED' in m.descrever(e.eventos[-1][1])


# ---------------- Parte 2: com o avaliador do professor ----------------

# Roda o cenário em outro processo (gazebo_falso.py) e devolve o resultado (dict).
def rodar_cenario(prazo=60.0, **kw):
    pytest.importorskip('rclpy')
    try:
        import warehouse_task_challenge.evaluator  # noqa: F401
    except ImportError:
        pytest.skip('warehouse_task_challenge não instalado')
    script = Path(__file__).resolve().parent / 'gazebo_falso.py'
    saida = subprocess.run([sys.executable, str(script), json.dumps(dict(kw, prazo=prazo))],
                           capture_output=True, text=True, timeout=prazo + 30)
    for linha in reversed(saida.stdout.splitlines()):
        if linha.startswith('RESULTADO '):
            return json.loads(linha[len('RESULTADO '):])
    raise AssertionError(saida.stdout[-3000:] + saida.stderr[-3000:])


# Modo da equipe, com o evento dinâmico no meio: plano, recusas, replanejamento e fim.
def test_protocolo_completo_com_evento_dinamico():
    r = rodar_cenario(alvo='protocolo', plano_da_equipe=True, evento=True,
                      atraso_evento=1.0, atraso_teleporte=0.3)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == ['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7']
    assert r['dinamico']
    # As três recusas provocadas chegaram e nada além delas foi recusado (no modo da
    # equipe não há alvo antes do navigate: wrong_task_for_current_station).
    assert sorted(r['rejeicoes']) == [
        'unknown_action', 'unknown_station', 'wrong_task_for_current_station']
    componentes = r['placar']['components']
    assert componentes['task_planning_and_dependency_validity'] == 8.0
    assert componentes['operation_execution'] == 8.0
    assert componentes['dynamic_replanning'] == 6.0
    assert not r['placar']['blocked_navigation_attempt']


# Modo automático (o padrão do challenge.yaml), estações sorteadas, sem evento.
def test_protocolo_modo_automatico_sorteado():
    r = rodar_cenario(alvo='protocolo', plano_da_equipe=False, evento=False,
                      sortear=True, semente=11)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED_INITIAL_MISSION'
    assert len(r['concluidas']) == 5
    assert r['placar']['components']['operation_execution'] == 8.0
