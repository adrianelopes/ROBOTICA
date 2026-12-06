# Issue 08: replanejamento com o robô a caminho da estação que vai ser bloqueada.
#
# O caso mais delicado do evento dinâmico: o DYNAMIC_CHANGE chega enquanto o robô
# está indo para a PACK que ele bloqueia. A árvore precisa interromper a ida
# (cancelar o objetivo do navegador), refazer o plano com as entregas
# redirecionadas e T6/T7, confirmar com o replan_ack e NUNCA pedir navigate para a
# estação bloqueada: isso zera os 6 pontos de "Replanejamento dinâmico".
#
# O Gazebo de mentira (gazebo_falso.py) dispara o evento no meio da primeira ida à
# PACK_A (no modo estático, é ela que o evento bloqueia). Roda nas duas versões da
# árvore: BehaviorTree.CPP ('bt', precisa do projeto_final_bt compilado) e py_trees
# ('arvore', a reserva; precisa do py_trees). Sem o que cada uma precisa, ela é pulada.

from pathlib import Path
import random
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from test_cliente_avaliador import rodar_cenario  # noqa: E402

TODAS = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7']


# Pula a versão da árvore que não pode rodar aqui.
def _precisa(alvo):
    if alvo == 'bt':
        try:
            from ament_index_python.packages import get_package_share_directory
            get_package_share_directory('projeto_final_bt')
        except (ImportError, LookupError):
            pytest.skip('projeto_final_bt não compilado')
        pytest.importorskip('projeto_final_bt.action')
    else:
        pytest.importorskip('py_trees')


# ROS_DOMAIN_ID próprio: não conversa com uma arena aberta na mesma máquina.
@pytest.fixture(autouse=True)
def _isolado(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randint(30, 90)))


@pytest.mark.parametrize('alvo', ['bt', 'arvore'])
def test_evento_com_o_robo_a_caminho_da_pack_bloqueada(alvo):
    _precisa(alvo)
    # Atraso grande: o evento só vem quando o robô sai em direção à PACK_A.
    r = rodar_cenario(alvo=alvo, plano_da_equipe=True, evento=True, atraso_evento=1000.0,
                      evento_a_caminho='PACK_A', atraso_teleporte=0.2, prazo=90.0)
    assert r['terminou'] and r['codigo'] == 0, r
    # O cenário aconteceu: o evento veio no meio da ida e bloqueou a PACK_A.
    assert r['evento_a_caminho'] and r['bloqueada'] == 'PACK_A', r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == TODAS
    # Nenhuma recusa: em especial, nenhum navigate para a estação bloqueada.
    assert r['rejeicoes'] == []
    placar = r['placar']
    assert not placar['blocked_navigation_attempt']
    assert placar['replan_acknowledged'] and placar['dynamic_plan_valid']
    assert placar['components']['dynamic_replanning'] == 6.0
    # Plano refeito com o menor caminho a partir de onde o robô estava.
    assert placar['components']['route_sequence_efficiency'] == 5.0
    # As entregas que iam para a PACK_A foram feitas na PACK_B (redirecionadas).
    estacoes = {tid: estacao for tid, estacao, _, _ in r['historico']}
    assert 'PACK_A' not in estacoes.values(), estacoes
    assert estacoes['T2'] == estacoes['T4'] == 'PACK_B'
    # A ida interrompida conta: a entrega que estava a caminho teve 2 objetivos (o
    # cancelado, para a PACK_A, e o novo, para a PACK_B); a outra, na mesma PACK, 0.
    idas = {tid: n for tid, _, _, n in r['historico']}
    assert idas['T2'] + idas['T4'] == 2, idas
