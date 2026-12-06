// Executor da árvore de comportamentos da tarefa (issue 07) no BehaviorTree.CPP v3.
//
// Escolhas:
// - A árvore fica em arvores/arvore_tarefa.xml, no formato do BehaviorTree.CPP:
//   abre no Groot e, com groot:=true, é monitorada ao vivo por ele (PublisherZMQ,
//   portas 1666 e 1667). É a mesma biblioteca das árvores do Nav2.
// - Este nó só decide a ORDEM das coisas (sequências, fallbacks, retry, reação ao
//   evento dinâmico). O que cada folha faz fica no nó Python habilidades_tarefa
//   (projeto_final/habilidades.py), que reaproveita o cliente do avaliador (issue
//   06), o plano ótimo, o Nav2, as faixas e o refúgio (issues 04 e 05), já testados.
// - Ações: cada folha manda um objetivo à ação /tarefa/habilidade com o nome da
//   habilidade e fica RUNNING até o resultado. Se a árvore interrompe a folha
//   (halt), o objetivo é cancelado e a habilidade para (inclusive o Nav2).
// - Condições: pergunta ao serviço /tarefa/condicao a cada tick, esperando a
//   resposta (é rápida). Sem resposta em espera_condicao_ms, conta como falsa.
// - Uma thread só: o executor gira entre os ticks, e as respostas só guardam
//   estado, que as folhas leem no tick seguinte.
//
// Uso (com o habilidades_tarefa rodando; ver o README do projeto_final):
//   ros2 run projeto_final_bt arvore_bt

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/loggers/bt_cout_logger.h"
#include "behaviortree_cpp_v3/loggers/bt_zmq_publisher.h"
#include "projeto_final_bt/action/habilidade.hpp"
#include "projeto_final_bt/srv/condicao.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using Habilidade = projeto_final_bt::action::Habilidade;
using Condicao = projeto_final_bt::srv::Condicao;
using GoalHandle = rclcpp_action::ClientGoalHandle<Habilidade>;

// Folhas da árvore: ID no XML -> nome da habilidade no habilidades_tarefa.
const std::vector<std::pair<std::string, std::string>> ACOES = {
  {"EsperarMissao", "esperar_missao"},
  {"EsperarNavegacao", "esperar_navegacao"},
  {"IniciarProva", "iniciar_prova"},
  {"ConsultarTarefas", "consultar_tarefas"},
  {"EnviarPlano", "enviar_plano"},
  {"ConfirmarReplanejamento", "confirmar_replanejamento"},
  {"EscolherTarefa", "escolher_tarefa"},
  {"PedirNavegacao", "pedir_navegacao"},
  {"PrepararNovaTentativa", "preparar_nova_tentativa"},
  {"IrAteEstacao", "ir_ate_estacao"},
  {"IrAteEstacaoExato", "ir_ate_estacao_exato"},
  {"EsperarChegada", "esperar_chegada"},
  {"Concluir", "concluir"},
};
const std::vector<std::pair<std::string, std::string>> CONDICOES = {
  {"ProvaTerminada", "prova_terminada"},
  {"PlanoEmDia", "plano_em_dia"},
  {"JaChegou", "ja_chegou"},
};

// O que as folhas compartilham: o nó, o executor e os clientes.
struct Ligacao
{
  rclcpp::Node::SharedPtr no;
  rclcpp::executors::SingleThreadedExecutor * executor;
  rclcpp_action::Client<Habilidade>::SharedPtr acao;
  rclcpp::Client<Condicao>::SharedPtr condicao;
  std::chrono::milliseconds espera_condicao;
};

// Ação: manda o objetivo no início e fica RUNNING até o resultado chegar.
class AcaoHabilidade : public BT::StatefulActionNode
{
public:
  AcaoHabilidade(
    const std::string & nome, const BT::NodeConfiguration & config,
    std::shared_ptr<Ligacao> ligacao, std::string habilidade)
  : BT::StatefulActionNode(nome, config), ligacao_(std::move(ligacao)),
    habilidade_(std::move(habilidade)) {}

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus onStart() override
  {
    // Cada objetivo tem o seu "pedido": respostas de um objetivo antigo (já
    // interrompido) mexem só no pedido dele, não no atual.
    pedido_ = std::make_shared<Pedido>();
    auto pedido = pedido_;
    std::weak_ptr<rclcpp_action::Client<Habilidade>> cliente = ligacao_->acao;
    rclcpp_action::Client<Habilidade>::SendGoalOptions opcoes;
    opcoes.goal_response_callback = [pedido, cliente](GoalHandle::SharedPtr handle) {
        if (!handle) {
          pedido->recusado = true;
          return;
        }
        pedido->handle = handle;
        // Interrompida antes de o objetivo ser aceito: cancela agora.
        if (pedido->cancelar) {
          if (auto c = cliente.lock()) {
            c->async_cancel_goal(handle);
          }
        }
      };
    opcoes.result_callback = [pedido](const GoalHandle::WrappedResult & resultado) {
        pedido->terminou = true;
        pedido->sucesso = resultado.code == rclcpp_action::ResultCode::SUCCEEDED &&
          resultado.result && resultado.result->sucesso;
      };
    Habilidade::Goal objetivo;
    objetivo.nome = habilidade_;
    ligacao_->acao->async_send_goal(objetivo, opcoes);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (pedido_->recusado) {
      RCLCPP_WARN(ligacao_->no->get_logger(), "%s: habilidade recusada.", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (pedido_->terminou) {
      return pedido_->sucesso ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    if (pedido_ && !pedido_->terminou) {
      pedido_->cancelar = true;
      if (pedido_->handle) {
        ligacao_->acao->async_cancel_goal(pedido_->handle);
      }
    }
    pedido_.reset();
  }

private:
  struct Pedido
  {
    bool recusado = false;
    bool terminou = false;
    bool sucesso = false;
    bool cancelar = false;
    GoalHandle::SharedPtr handle;
  };

  std::shared_ptr<Ligacao> ligacao_;
  std::string habilidade_;
  std::shared_ptr<Pedido> pedido_;
};

// Pergunta uma condição ao habilidades_tarefa e espera a resposta (é rápida).
// Devolve false se ela não vier a tempo (e diz isso em "respondeu").
bool perguntar(Ligacao & ligacao, const std::string & condicao, bool & respondeu)
{
  auto pedido = std::make_shared<Condicao::Request>();
  pedido->nome = condicao;
  auto futuro = ligacao.condicao->async_send_request(pedido);
  auto retorno = ligacao.executor->spin_until_future_complete(
    futuro.future, ligacao.espera_condicao);
  respondeu = retorno == rclcpp::FutureReturnCode::SUCCESS;
  if (!respondeu) {
    ligacao.condicao->remove_pending_request(futuro.request_id);
    return false;
  }
  return futuro.future.get()->verdadeira;
}

// Condição da árvore: SUCCESS se o habilidades_tarefa disser que é verdadeira.
class CondicaoHabilidade : public BT::ConditionNode
{
public:
  CondicaoHabilidade(
    const std::string & nome, const BT::NodeConfiguration & config,
    std::shared_ptr<Ligacao> ligacao, std::string condicao)
  : BT::ConditionNode(nome, config), ligacao_(std::move(ligacao)),
    condicao_(std::move(condicao)), relogio_(RCL_STEADY_TIME) {}

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    bool respondeu = false;
    const bool verdadeira = perguntar(*ligacao_, condicao_, respondeu);
    if (!respondeu) {
      RCLCPP_WARN_THROTTLE(
        ligacao_->no->get_logger(), relogio_, 2000,
        "%s: sem resposta do habilidades_tarefa; conta como falsa.", name().c_str());
    }
    return verdadeira ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<Ligacao> ligacao_;
  std::string condicao_;
  rclcpp::Clock relogio_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto no = std::make_shared<rclcpp::Node>("arvore_bt");
  const std::string padrao =
    ament_index_cpp::get_package_share_directory("projeto_final_bt") + "/arvores/arvore_tarefa.xml";
  const auto arquivo = no->declare_parameter<std::string>("arvore", padrao);
  const auto periodo = std::chrono::milliseconds(no->declare_parameter<int>("periodo_ms", 100));
  const bool groot = no->declare_parameter<bool>("groot", true);
  const bool transicoes = no->declare_parameter<bool>("mostrar_transicoes", false);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(no);
  auto ligacao = std::make_shared<Ligacao>();
  ligacao->no = no;
  ligacao->executor = &executor;
  ligacao->acao = rclcpp_action::create_client<Habilidade>(no, "/tarefa/habilidade");
  ligacao->condicao = no->create_client<Condicao>("/tarefa/condicao");
  ligacao->espera_condicao =
    std::chrono::milliseconds(no->declare_parameter<int>("espera_condicao_ms", 500));

  // Espera o habilidades_tarefa (ação e serviço) antes de montar a árvore.
  auto aviso = std::chrono::steady_clock::now() - 10s;
  while (rclcpp::ok() &&
    !(ligacao->acao->action_server_is_ready() && ligacao->condicao->service_is_ready()))
  {
    if (std::chrono::steady_clock::now() - aviso > 5s) {
      RCLCPP_INFO(no->get_logger(), "Esperando o habilidades_tarefa (/tarefa/habilidade) ...");
      aviso = std::chrono::steady_clock::now();
    }
    executor.spin_some();
    std::this_thread::sleep_for(100ms);
  }

  BT::BehaviorTreeFactory fabrica;
  for (const auto & [id, habilidade] : ACOES) {
    BT::NodeBuilder construtor = [ligacao, habilidade = habilidade](
      const std::string & nome, const BT::NodeConfiguration & config) {
        return std::make_unique<AcaoHabilidade>(nome, config, ligacao, habilidade);
      };
    fabrica.registerBuilder<AcaoHabilidade>(id, construtor);
  }
  for (const auto & [id, condicao] : CONDICOES) {
    BT::NodeBuilder construtor = [ligacao, condicao = condicao](
      const std::string & nome, const BT::NodeConfiguration & config) {
        return std::make_unique<CondicaoHabilidade>(nome, config, ligacao, condicao);
      };
    fabrica.registerBuilder<CondicaoHabilidade>(id, construtor);
  }

  BT::Tree arvore;
  try {
    arvore = fabrica.createTreeFromFile(arquivo);
  } catch (const std::exception & erro) {
    RCLCPP_FATAL(no->get_logger(), "Árvore %s inválida: %s", arquivo.c_str(), erro.what());
    rclcpp::shutdown();
    return 1;
  }
  RCLCPP_INFO(no->get_logger(), "Árvore (BehaviorTree.CPP) de %s:", arquivo.c_str());
  BT::printTreeRecursively(arvore.rootNode());

  // Groot: monitor ao vivo (Groot 1, modo Monitor, localhost). Só uma árvore por vez.
  std::unique_ptr<BT::PublisherZMQ> monitor;
  if (groot) {
    try {
      monitor = std::make_unique<BT::PublisherZMQ>(arvore);
      RCLCPP_INFO(no->get_logger(), "Groot: monitor ligado (portas 1666 e 1667).");
    } catch (const std::exception & erro) {
      RCLCPP_WARN(no->get_logger(), "Groot: monitor desligado (%s).", erro.what());
    }
  }
  std::unique_ptr<BT::StdCoutLogger> registro;
  if (transicoes) {
    registro = std::make_unique<BT::StdCoutLogger>(arvore);
  }

  int codigo = 1;
  bool sem_servidor = false;
  auto sem_servidor_desde = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    // A raiz dá SUCCESS ao fim de cada tarefa (ou replanejamento) e recomeça no
    // tick seguinte. A árvore só termina quando a prova termina.
    if (arvore.tickRoot() == BT::NodeStatus::SUCCESS) {
      bool respondeu = false;
      if (perguntar(*ligacao, "prova_terminada", respondeu)) {
        RCLCPP_INFO(no->get_logger(), "Prova terminada: a árvore chegou ao fim.");
        codigo = 0;
        break;
      }
    }
    executor.spin_some();
    // O habilidades_tarefa sumiu (Ctrl+C nele, ou terminou): não há o que fazer.
    if (!ligacao->condicao->service_is_ready()) {
      if (!sem_servidor) {
        sem_servidor = true;
        sem_servidor_desde = std::chrono::steady_clock::now();
      } else if (std::chrono::steady_clock::now() - sem_servidor_desde > 5s) {
        RCLCPP_ERROR(no->get_logger(), "O habilidades_tarefa parou de responder; saindo.");
        break;
      }
    } else {
      sem_servidor = false;
    }
    std::this_thread::sleep_for(periodo);
  }

  // Ctrl+C não é erro: só "o habilidades_tarefa parou de responder" é.
  if (!rclcpp::ok()) {
    codigo = 0;
  }
  // Interrompe o que estiver rodando (cancela os objetivos) e deixa os pedidos saírem.
  arvore.haltTree();
  for (int i = 0; i < 5 && rclcpp::ok(); ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(20ms);
  }
  rclcpp::shutdown();
  return codigo;
}
