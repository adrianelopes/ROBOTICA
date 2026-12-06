# Teleporte do robô no Gazebo, só para TESTES (issues 06 e 07).
#
# Coloca o robô direto numa estação com /gazebo/set_entity_state (o mesmo serviço
# que o avaliador usa para mover os obstáculos). Assim dá para testar o cliente do
# avaliador e a árvore da tarefa sem o Nav2, como pede a issue 07 ("testar T1 a T5
# teletransportando o robô"). Na prova o robô anda pelo Nav2; isto nunca entra lá.
#
# Escolhas:
# - Vai ao ponto de aproximação da estação (aproximacao.py), não à estação exata:
#   no sorteio uma estação pode cair colada num painel de estante, e pôr o robô
#   dentro de uma colisão faz o Gazebo jogá-lo longe.
# - Mantém a altura que o robô tem agora (lida de /gazebo/model_states), para ele
#   não cair nem afundar no piso.

import math

from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import SetEntityState

# Altura usada antes de saber a do robô (o spawn é em z = 0,1 e ele assenta abaixo).
ALTURA_PADRAO = 0.05


# Teleporta o robô no Gazebo (só testes) e acompanha a pose verdadeira dele.
class Teleporte:

    # Cria o cliente do serviço e acompanha a pose verdadeira do robô.
    def __init__(self, no, robot_name='my_robot', servico='/gazebo/set_entity_state'):
        self.no = no
        self.robot_name = robot_name
        self.cliente = no.create_client(SetEntityState, servico)
        self.real = None   # (x, y, z) verdadeiro, só para o teste
        no.create_subscription(ModelStates, '/gazebo/model_states', self._real_cb, 10)

    def _real_cb(self, msg):
        if self.robot_name in msg.name:
            p = msg.pose[msg.name.index(self.robot_name)].position
            self.real = (p.x, p.y, p.z)

    # O serviço do Gazebo está disponível.
    def pronto(self):
        return self.cliente.service_is_ready()

    # Pede para pôr o robô em (x, y) com orientação yaw. Devolve o Future da chamada.
    def mover(self, x, y, yaw=0.0):
        pedido = SetEntityState.Request()
        pedido.state = EntityState()
        pedido.state.name = self.robot_name
        pedido.state.reference_frame = 'world'
        pedido.state.pose.position.x = float(x)
        pedido.state.pose.position.y = float(y)
        z = self.real[2] if self.real is not None else ALTURA_PADRAO
        pedido.state.pose.position.z = max(z, 0.0) + 0.01
        pedido.state.pose.orientation.z = math.sin(yaw / 2.0)
        pedido.state.pose.orientation.w = math.cos(yaw / 2.0)
        return self.cliente.call_async(pedido)
