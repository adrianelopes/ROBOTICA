# Issue 07: árvore de comportamentos da tarefa no BehaviorTree.CPP.
#
# Os mesmos cenários da versão em py_trees (test_arvore_tarefa.py), agora com a
# árvore do projeto_final_bt (arvore_bt, C++) e as habilidades em Python
# (habilidades.py, navegacao:=teleporte), contra o avaliador do professor com o
# Gazebo de mentira (gazebo_falso.py). Precisa do projeto_final_bt compilado;
# sem ele os testes são pulados.
#
# Cada teste roda num ROS_DOMAIN_ID próprio: assim não conversa com uma arena
# que esteja aberta na mesma máquina (o avaliador dela responderia também).

from pathlib import Path
import random
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from test_cliente_avaliador import rodar_cenario  # noqa: E402

TODAS = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7']


# Caminho do XML da árvore no pacote projeto_final_bt (instalado), ou pula.
def _arvore_xml():
    try:
        from ament_index_python.packages import get_package_share_directory
        pasta = Path(get_package_share_directory('projeto_final_bt'))
    except (ImportError, LookupError):
        pytest.skip('projeto_final_bt não compilado')
    return pasta / 'arvores' / 'arvore_tarefa.xml'


@pytest.fixture(autouse=True)
def _isolado(monkeypatch):
    _arvore_xml()
    pytest.importorskip('projeto_final_bt.action')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randint(30, 90)))


# A árvore do XML tem a estrutura documentada, e toda folha tem habilidade ou condição.
def test_estrutura_da_arvore():
    from projeto_final.habilidades import CONDICOES
    raiz = ET.parse(_arvore_xml()).getroot()
    arvore = raiz.find('BehaviorTree')
    prova = arvore.find('Sequence')
    assert [f.get('name') for f in prova] == [
        'Missão recebida?', 'Navegação pronta?', 'Iniciar prova', 'Executar']
    executar = prova[3]
    assert executar.tag == 'ReactiveFallback'
    assert [f.tag for f in executar] == ['ProvaTerminada', 'ReactiveSequence', 'Sequence']
    assert raiz.find('.//RetryUntilSuccessful').get('num_attempts') == '5'
    # Modelos para o Groot: cada folha usada na árvore está no TreeNodesModel.
    modelos = {n.get('ID'): n.tag for n in raiz.find('TreeNodesModel')}
    controles = {'Sequence', 'Fallback', 'ReactiveFallback', 'ReactiveSequence', 'Inverter',
                 'RetryUntilSuccessful'}
    folhas = {n.tag for n in arvore.iter() if n.tag not in controles | {'BehaviorTree'}}
    assert folhas == set(modelos)
    # As condições do XML existem no habilidades.py (em minúsculas com _).
    condicoes = {'ProvaTerminada': 'prova_terminada', 'PlanoEmDia': 'plano_em_dia',
                 'JaChegou': 'ja_chegou'}
    assert {i for i, tag in modelos.items() if tag == 'Condition'} == set(condicoes)
    assert set(condicoes.values()) == set(CONDICOES)


# T1 a T5 com teleporte, plano da equipe, sem evento.
def test_arvore_bt_t1_a_t5():
    r = rodar_cenario(alvo='bt', plano_da_equipe=True, evento=False)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED_INITIAL_MISSION'
    assert r['concluidas'] == TODAS[:5]
    assert r['rejeicoes'] == []
    assert r['placar']['components']['task_planning_and_dependency_validity'] == 8.0
    assert r['placar']['components']['operation_execution'] == 8.0
    # T2 e T4 são na mesma PACK: uma ida só, a chegada é mantida pelo avaliador.
    assert r['pedidos'] == 4
    assert r['codigo_arvore'] == 0


# Evento dinâmico no meio da missão: interrompe, replaneja, confirma e termina.
def test_arvore_bt_com_evento_dinamico():
    r = rodar_cenario(alvo='bt', plano_da_equipe=True, evento=True,
                      atraso_evento=1.0, atraso_teleporte=0.4)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == TODAS
    assert r['dinamico']
    assert r['rejeicoes'] == []
    placar = r['placar']
    assert placar['components']['dynamic_replanning'] == 6.0
    assert placar['replan_acknowledged'] and not placar['blocked_navigation_attempt']
    assert len(r['historico']) == 7
    assert all(estacao != 'PACK_A' for tid, estacao, _, _ in r['historico']
               if tid in ('T6', 'T7'))


# Modo automático (padrão do challenge.yaml) com sorteio e evento.
def test_arvore_bt_modo_automatico_sorteado():
    r = rodar_cenario(alvo='bt', plano_da_equipe=False, evento=True,
                      atraso_evento=1.0, atraso_teleporte=0.4, sortear=True, semente=5)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == TODAS
    assert r['rejeicoes'] == []


# Falhas de navegação: o "Nav2" desiste 6 vezes seguidas na segunda estação (as 5
# tentativas do Retry e o ponto exato), depois dá um "chegou" falso, 0,8 m ao lado.
# A árvore manda navigate de novo, descarta o "chegou" falso e termina a missão.
def test_arvore_bt_trata_falhas_de_navegacao():
    r = rodar_cenario(alvo='bt', plano_da_equipe=True, evento=False,
                      falhas=6, falhar_no=2, deslocar_no=8, prazo=90.0)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['concluidas'] == TODAS[:5]
    idas = {tid: n for tid, _, _, n in r['historico']}
    assert len(idas) == 5
    assert sorted(idas.values()) == [0, 1, 1, 1, 8]
    assert r['pedidos'] == 11
    assert r['rejeicoes'] == []
