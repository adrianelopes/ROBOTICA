# Issue 07: árvore de comportamentos da tarefa.
#
# A árvore inteira (arvore_tarefa.py, navegacao:=teleporte) roda contra o
# avaliador do professor com o Gazebo de mentira (gazebo_falso.py), em outro
# processo. Precisa do py_trees (sudo apt install ros-humble-py-trees); sem ele
# os testes são pulados.

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))

from test_cliente_avaliador import rodar_cenario  # noqa: E402

TODAS = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7']


@pytest.fixture(autouse=True)
def _precisa_py_trees():
    pytest.importorskip('py_trees')


# A árvore está montada como no comentário do arvore_tarefa.py.
def test_estrutura_da_arvore():
    py_trees = pytest.importorskip('py_trees')
    pytest.importorskip('rclpy')
    from projeto_final import arvore_tarefa as a

    class Falso:
        def __getattr__(self, nome):
            return lambda *args, **kw: None

    ctx = a.Contexto(Falso(), Falso(), None, lambda: 0.0, Falso())
    raiz = a.criar_arvore(ctx)
    nomes = [n.name for n in raiz.iterate()]
    for nome in ('Missão recebida?', 'Navegação pronta?', 'Iniciar prova', 'Executar',
                 'Prova terminada?', 'Replanejar', 'Consultar tarefas', 'Enviar plano',
                 'Confirmar replanejamento', 'Escolher tarefa', 'Já chegou?',
                 'Pedir navegação', 'Ir até a estação', 'Esperar ARRIVED',
                 'Ir até a estação (exato)', 'Concluir'):
        assert nome in nomes, nome
    executar = next(n for n in raiz.iterate() if n.name == 'Executar')
    # O replanejamento vem antes da tarefa: interrompe a tarefa quando chega o evento.
    assert [c.name for c in executar.children] == [
        'Prova terminada?', 'Replanejar', 'Fazer próxima tarefa']
    assert isinstance(executar, py_trees.composites.Selector) and not executar.memory


# T1 a T5 com teleporte, plano da equipe, sem evento.
def test_arvore_t1_a_t5():
    r = rodar_cenario(alvo='arvore', plano_da_equipe=True, evento=False)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED_INITIAL_MISSION'
    assert r['concluidas'] == TODAS[:5]
    assert r['rejeicoes'] == []
    assert r['placar']['components']['task_planning_and_dependency_validity'] == 8.0
    assert r['placar']['components']['operation_execution'] == 8.0
    # T2 e T4 são na mesma PACK: uma ida só, a chegada é mantida pelo avaliador.
    assert r['pedidos'] == 4


# Evento dinâmico no meio da missão: interrompe, replaneja, confirma e termina.
def test_arvore_com_evento_dinamico():
    r = rodar_cenario(alvo='arvore', plano_da_equipe=True, evento=True,
                      atraso_evento=1.0, atraso_teleporte=0.4)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == TODAS
    assert r['dinamico']
    assert r['rejeicoes'] == []
    placar = r['placar']
    assert placar['components']['dynamic_replanning'] == 6.0
    assert placar['replan_acknowledged'] and not placar['blocked_navigation_attempt']
    # Depois do evento as entregas pendentes não vão mais à PACK bloqueada.
    assert len(r['historico']) == 7
    assert all(estacao != 'PACK_A' for tid, estacao, _, _ in r['historico']
               if tid in ('T6', 'T7'))


# Modo automático (padrão do challenge.yaml) com sorteio e evento.
def test_arvore_modo_automatico_sorteado():
    r = rodar_cenario(alvo='arvore', plano_da_equipe=False, evento=True,
                      atraso_evento=1.0, atraso_teleporte=0.4, sortear=True, semente=5)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['motivo_fim'] == 'COMPLETED'
    assert r['concluidas'] == TODAS
    assert r['rejeicoes'] == []


# Falhas de navegação: o Nav2 desiste 6 vezes seguidas na segunda estação (as 5
# tentativas do Retry e o ponto exato), depois dá um "chegou" falso, 0,8 m ao lado.
# A árvore manda navigate de novo, descarta o "chegou" falso e termina a missão.
def test_arvore_trata_falhas_de_navegacao():
    r = rodar_cenario(alvo='arvore', plano_da_equipe=True, evento=False,
                      falhas=6, falhar_no=2, deslocar_no=8, prazo=90.0)
    assert r['terminou'] and r['codigo'] == 0, r
    assert r['concluidas'] == TODAS[:5]
    idas = {tid: n for tid, _, _, n in r['historico']}
    assert len(idas) == 5
    # 2a tarefa: 6 recusas + 1 "chegou" falso + 1 certa; as outras, 1 cada (T4 nenhuma:
    # é na mesma PACK da T2).
    assert sorted(idas.values()) == [0, 1, 1, 1, 8]
    assert r['pedidos'] == 11
    assert r['rejeicoes'] == []
