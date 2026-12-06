# Mede a pontuação em várias provas completas seguidas (issue 09).
#
# Cada rodada: abre a arena (arena_teste.launch.py, perfil arena_tarefa.yaml = a
# configuração da prova: sorteio, obstáculos móveis, evento dinâmico e plano da
# equipe), sobe a solução (solucao.launch.py), mede a folga até os obstáculos (o
# mesmo cálculo do medir_colisoes), espera o FINISHED do avaliador, anota o placar
# e fecha tudo. No fim mostra uma tabela pronta para o README e grava um CSV.
#
# Escolhas:
# - Gazebo sem janela (headless:=true) e sem RViz/Groot: a rodada não depende de
#   alguém olhando e a CPU sobra para a simulação (o SLAM e os EKFs sofrem com a
#   CPU cheia).
# - Se a prova não começa (por exemplo, a falha intermitente em que o controlador
#   das rodas não sobe e o frame odom não aparece), a rodada é refeita uma vez e
#   não entra na conta como prova ruim: é falha ao subir, não da solução.
# - Recusa começar se já houver um Gazebo aberto: o fim de cada rodada fecha o
#   Gazebo, e o avaliador de outra arena responderia junto.
# - A saída de cada launch vai para um .log na pasta de resultados, para conferir
#   o que aconteceu numa rodada ruim.
#
# Uso (a partir de ~/ros2_ws/src, com o workspace compilado e "sourced"):
#   ros2 run projeto_final medir_rodadas --ros-args -p rodadas:=5
#   (-p arvore:=py_trees mede a reserva; -p headless:=false mostra o Gazebo)

import csv
from datetime import datetime
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .medir_colisoes import MedirColisoes, nome_curto

# Componentes do placar do avaliador, na ordem da tabela, com o nome curto da coluna.
COMPONENTES = [
    ('task_planning_and_dependency_validity', 'planejamento'),
    ('route_sequence_efficiency', 'sequencia'),
    ('operation_execution', 'execucao'),
    ('dynamic_replanning', 'replanejamento'),
    ('time_efficiency', 'tempo_pts'),
]
OBSTACULOS = ('cart_1', 'cart_2', 'drum_1')


# Acompanha o avaliador da rodada atual: início, fim, semente e placar.
class Observador(Node):

    def __init__(self):
        super().__init__('medir_rodadas')
        travado = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/challenge04/events', self._evento_cb, 50)
        self.create_subscription(String, '/challenge04/mission', self._missao_cb, travado)
        self.create_subscription(String, '/challenge04/score', self._placar_cb, travado)
        self.get_task = self.create_client(Trigger, '/challenge04/get_task')
        self.zerar()

    # Esquece o que sabia da rodada anterior.
    def zerar(self):
        self.iniciou = False
        self.fim = None
        self.semente = None
        self.placar = None

    def _evento_cb(self, msg):
        evento = json.loads(msg.data)
        if evento.get('event') == 'STARTED':
            self.iniciou = True
        elif evento.get('event') == 'FINISHED':
            self.fim = evento

    def _missao_cb(self, msg):
        cenario = json.loads(msg.data).get('scenario') or {}
        self.semente = cenario.get('seed')

    def _placar_cb(self, msg):
        self.placar = json.loads(msg.data)


# Sobe um comando num grupo de processos próprio, com a saída num arquivo.
def iniciar(comando, arquivo_log):
    log = open(arquivo_log, 'w', encoding='utf-8')
    return subprocess.Popen(comando, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True), log


# Fecha um launch: Ctrl+C no grupo inteiro e, se não sair em "prazo" s, mata.
def encerrar(processo, prazo=20.0):
    if processo is None or processo.poll() is not None:
        return
    try:
        os.killpg(processo.pid, signal.SIGINT)
        processo.wait(timeout=prazo)
    except subprocess.TimeoutExpired:
        os.killpg(processo.pid, signal.SIGKILL)
        processo.wait()
    except ProcessLookupError:
        pass


# Restos de Gazebo e memória compartilhada do DDS de processos mortos. Erros aqui
# não podem esconder o resultado da rodada. O "fastdds" do Humble é um script de
# shell sem "#!", por isso vai pelo shell.
def limpar():
    for comando in (['pkill', '-x', 'gzserver'], ['pkill', '-x', 'gzclient'],
                    'fastdds shm clean'):
        try:
            subprocess.run(comando, capture_output=True, timeout=20,
                           shell=isinstance(comando, str))
        except (OSError, subprocess.SubprocessError):
            pass
    time.sleep(3.0)


# Diz se já há um gzserver rodando.
def gazebo_aberto():
    return subprocess.run(['pgrep', '-x', 'gzserver'], capture_output=True).returncode == 0


# Faz as rodadas: sobe a arena e a solução, mede, anota e fecha tudo.
class MedirRodadas:

    def __init__(self, no, executor):
        self.no = no
        self.executor = executor
        self.log = no.get_logger()
        self.rodadas = int(no.declare_parameter('rodadas', 3).value)
        self.perfil = no.declare_parameter('perfil', 'arena_tarefa.yaml').value
        self.arvore = no.declare_parameter('arvore', 'bt').value
        self.headless = bool(no.declare_parameter('headless', True).value)
        self.prazo_partida = float(no.declare_parameter('prazo_partida', 180.0).value)
        self.prazo_prova = float(no.declare_parameter('prazo_prova', 700.0).value)
        carimbo = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.pasta = os.path.abspath(os.path.join(
            no.declare_parameter('pasta', 'resultados').value, f'rodadas_{carimbo}'))
        os.makedirs(self.pasta, exist_ok=True)

    # Gira o executor até condicao() ou "prazo" s. Devolve se ficou verdadeira.
    def esperar(self, condicao, prazo):
        fim = time.monotonic() + prazo
        while rclpy.ok() and time.monotonic() < fim:
            if condicao():
                return True
            self.executor.spin_once(timeout_sec=0.1)
        return condicao()

    # Uma prova completa. Devolve o dict da linha da tabela, ou None se não começou.
    def rodada(self, numero, tentativa):
        nome = f'rodada{numero}' + (f'_tentativa{tentativa}' if tentativa > 1 else '')
        self.no.zerar()
        arena = solucao = medidor = None
        logs = []
        try:
            arena, log = iniciar(
                ['ros2', 'launch', 'projeto_final', 'arena_teste.launch.py',
                 f'perfil:={self.perfil}', f'headless:={str(self.headless).lower()}'],
                os.path.join(self.pasta, f'{nome}_arena.log'))
            logs.append(log)
            if not self.esperar(self.no.get_task.service_is_ready, 120.0):
                self.log.error(f'{nome}: o avaliador não apareceu em 120 s.')
                return None
            medidor = MedirColisoes()
            self.executor.add_node(medidor)
            solucao, log = iniciar(
                ['ros2', 'launch', 'projeto_final', 'solucao.launch.py', 'rviz:=false',
                 'groot:=false', 'fechar_no_fim:=true', f'arvore:={self.arvore}'],
                os.path.join(self.pasta, f'{nome}_solucao.log'))
            logs.append(log)
            if not self.esperar(lambda: self.no.iniciou, self.prazo_partida):
                self.log.error(f'{nome}: a prova não começou em {self.prazo_partida:.0f} s '
                               '(ver o _solucao.log: controladores, Nav2 ou EKF).')
                return None
            inicio = time.monotonic()
            self.log.info(f'{nome}: prova iniciada (semente {self.no.semente}).')
            self.esperar(lambda: self.no.fim is not None, self.prazo_prova)
            self.esperar(lambda: False, 1.0)   # últimas mensagens (placar, model_states)
            return self.linha(numero, medidor, time.monotonic() - inicio)
        finally:
            encerrar(solucao)
            encerrar(arena)
            if medidor is not None:
                self.executor.remove_node(medidor)
                medidor.destroy_node()
            for log in logs:
                log.close()
            limpar()

    # Monta a linha da tabela com o placar e as folgas da rodada.
    def linha(self, numero, medidor, duracao):
        fim = self.no.fim or {}
        placar = fim.get('score') or self.no.placar or {}
        componentes = placar.get('components') or {}
        linha = {
            'rodada': numero, 'semente': self.no.semente,
            'fim': fim.get('reason', 'SEM FIM (prazo da rodada)'),
            'tarefas': len(placar.get('completed_tasks') or []),
            'total': placar.get('total'), 'maximo': placar.get('maximum'),
            'tempo_s': placar.get('elapsed_sec', round(duracao, 1)),
        }
        for chave, coluna in COMPONENTES:
            linha[coluna] = componentes.get(chave)
        folgas = {nome_curto(n): f for n, f in medidor.folga_min.items()}
        for nome in OBSTACULOS:
            folga = folgas.get(nome, math.inf)
            linha[f'folga_{nome}'] = round(folga, 2) if folga < math.inf else None
        linha['contatos'] = len(medidor.contatos)
        linha['detalhe_contatos'] = '; '.join(
            f'{nome_curto(n)} em ({x:+.1f}, {y:+.1f}), {quem}'
            for _, n, x, y, _, quem in medidor.contatos)
        return linha

    # Faz as rodadas (refazendo uma vez a que não começa) e mostra a tabela.
    def executar(self):
        if gazebo_aberto():
            self.log.error('Já há um Gazebo aberto: feche-o antes (pkill -x gzserver).')
            return 1
        self.log.info(f'{self.rodadas} rodada(s), perfil {self.perfil}, árvore {self.arvore}. '
                      f'Resultados em {self.pasta}')
        linhas = []
        for numero in range(1, self.rodadas + 1):
            linha = None
            for tentativa in (1, 2):
                if not rclpy.ok():
                    break
                self.log.info(f'Rodada {numero} de {self.rodadas}'
                              + (' (de novo: a anterior não começou)' if tentativa > 1 else ''))
                linha = self.rodada(numero, tentativa)
                if linha is not None:
                    break
            if linha is None:
                linha = {'rodada': numero, 'fim': 'NÃO COMEÇOU (2 tentativas)'}
            linhas.append(linha)
            self.log.info(f'Rodada {numero}: {linha.get("fim")}, {linha.get("total")} pontos, '
                          f'{linha.get("contatos", "-")} contato(s).')
            self.gravar(linhas)
        print(self.tabela(linhas), flush=True)
        completas = [x for x in linhas if str(x.get('fim')).startswith('COMPLETED')]
        return 0 if len(completas) == len(linhas) else 1

    # Grava o CSV (a cada rodada, para não perder nada se algo travar).
    def gravar(self, linhas):
        colunas = ['rodada', 'semente', 'fim', 'tarefas', 'total', 'maximo', 'tempo_s'] + \
            [c for _, c in COMPONENTES] + [f'folga_{n}' for n in OBSTACULOS] + \
            ['contatos', 'detalhe_contatos']
        with open(os.path.join(self.pasta, 'rodadas.csv'), 'w', newline='',
                  encoding='utf-8') as f:
            escritor = csv.DictWriter(f, fieldnames=colunas, extrasaction='ignore')
            escritor.writeheader()
            escritor.writerows(linhas)

    # Tabela em Markdown (para o README) e um resumo.
    def tabela(self, linhas):
        # Número com vírgula decimal ('-' se não houver).
        def num(valor, casas=2):
            return '-' if valor is None else f'{valor:.{casas}f}'.replace('.', ',')

        titulo = f'=== {len(linhas)} rodada(s), árvore {self.arvore}, perfil {self.perfil} ==='
        saida = ['', titulo,
                 '', '| Rodada | Semente | Fim | Tarefas | Placar | Tempo | Contatos | '
                 'Folga mínima (cart_1 / cart_2 / drum_1) |',
                 '|---|---|---|---|---|---|---|---|']
        for x in linhas:
            folgas = ' / '.join(num(x.get(f'folga_{n}')) for n in OBSTACULOS)
            saida.append(
                f'| {x["rodada"]} | {x.get("semente", "-")} | `{x.get("fim")}` | '
                f'{x.get("tarefas", "-")} de 7 | '
                f'{num(x.get("total"))} / {num(x.get("maximo"), 0)} | '
                f'{num(x.get("tempo_s"), 0)} s | {x.get("contatos", "-")} | {folgas} |')
        totais = [x['total'] for x in linhas if x.get('total') is not None]
        completas = sum(1 for x in linhas if str(x.get('fim')).startswith('COMPLETED'))
        contatos = sum(x.get('contatos') or 0 for x in linhas)
        saida.append('')
        if totais:
            saida.append(f'Placar: média {num(sum(totais) / len(totais))}, mínimo '
                         f'{num(min(totais))}, máximo {num(max(totais))}. Completas: '
                         f'{completas} de {len(linhas)}. Contatos: {contatos}.')
        for x in linhas:
            if x.get('detalhe_contatos'):
                saida.append(f'Rodada {x["rodada"]}: {x["detalhe_contatos"]}')
        saida.append(f'CSV e logs em {self.pasta}')
        return '\n'.join(saida)


def main(args=None):
    rclpy.init(args=args)
    no = Observador()
    executor = SingleThreadedExecutor()
    executor.add_node(no)
    medir = MedirRodadas(no, executor)
    codigo = 1
    try:
        codigo = medir.executar()
    except KeyboardInterrupt:
        print('\nInterrompido: as rodadas já feitas estão no CSV.', flush=True)
    finally:
        try:
            no.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass
    sys.exit(codigo)


if __name__ == '__main__':
    main()
