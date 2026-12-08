// Implementação do planejador por força bruta. Ver planejador.hpp.
#include "missao_armazem/planejador.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace missao_armazem
{

namespace
{

// Procura uma tarefa pelo id. Retorna nullptr se não existir.
const Tarefa * buscar(const std::vector<Tarefa> & tarefas, const std::string & id)
{
  for (const auto & t : tarefas) {
    if (t.id == id) {
      return &t;
    }
  }
  return nullptr;
}

}  // namespace

double custo_da_ordem(
  const std::vector<std::string> & ordem,
  const std::vector<Tarefa> & tarefas,
  const std::map<std::string, Estacao> & estacoes,
  double x0, double y0)
{
  double total = 0.0;
  double x = x0;
  double y = y0;
  for (const auto & id : ordem) {
    const Tarefa * t = buscar(tarefas, id);
    const Estacao & e = estacoes.at(t->estacao);
    total += std::hypot(e.x - x, e.y - y);
    x = e.x;
    y = e.y;
  }
  return total;
}

Plano planejar(
  const std::vector<Tarefa> & tarefas,
  const std::map<std::string, Estacao> & estacoes,
  const std::set<std::string> & concluidas,
  const std::set<std::string> & bloqueadas,
  double x0, double y0)
{
  Plano plano;

  // 1. Separa as tarefas pendentes e confere se dá para executá-las.
  std::vector<std::string> pendentes;
  for (const auto & t : tarefas) {
    if (concluidas.count(t.id)) {
      continue;
    }
    if (!estacoes.count(t.estacao)) {
      plano.erro = "tarefa " + t.id + " usa estacao desconhecida " + t.estacao;
      return plano;
    }
    if (bloqueadas.count(t.estacao)) {
      plano.erro = "tarefa " + t.id + " esta na estacao bloqueada " + t.estacao;
      return plano;
    }
    pendentes.push_back(t.id);
  }
  if (pendentes.empty()) {
    plano.valido = true;  // nada a fazer
    return plano;
  }
  if (pendentes.size() > max_tarefas_forca_bruta) {
    plano.erro = "tarefas demais para forca bruta";
    return plano;
  }

  // 2. Para cada tarefa pendente, guarda quais dependências ainda faltam.
  //    Dependência concluída (ou que não está na missão) já conta como cumprida.
  const std::set<std::string> conjunto_pendente(pendentes.begin(), pendentes.end());
  std::map<std::string, std::vector<std::string>> deps_pendentes;
  for (const auto & id : pendentes) {
    for (const auto & dep : buscar(tarefas, id)->depende_de) {
      if (conjunto_pendente.count(dep)) {
        deps_pendentes[id].push_back(dep);
      }
    }
  }

  // 3. Testa todas as permutações. std::next_permutation exige começar ordenado.
  std::sort(pendentes.begin(), pendentes.end());
  double melhor = std::numeric_limits<double>::infinity();
  do {
    // Descarta a ordem se alguma tarefa aparece antes de uma dependência dela.
    std::map<std::string, std::size_t> posicao;
    for (std::size_t i = 0; i < pendentes.size(); ++i) {
      posicao[pendentes[i]] = i;
    }
    bool respeita = true;
    for (const auto & [id, deps] : deps_pendentes) {
      for (const auto & dep : deps) {
        if (posicao[dep] > posicao[id]) {
          respeita = false;
        }
      }
    }
    if (!respeita) {
      continue;
    }

    const double custo = custo_da_ordem(pendentes, tarefas, estacoes, x0, y0);
    if (custo < melhor - 1e-9) {
      melhor = custo;
      plano.ordem = pendentes;
    }
  } while (std::next_permutation(pendentes.begin(), pendentes.end()));

  if (plano.ordem.empty()) {
    plano.erro = "dependencias circulares: nenhuma ordem valida";
    return plano;
  }
  plano.valido = true;
  plano.custo = melhor;
  return plano;
}

}  // namespace missao_armazem
