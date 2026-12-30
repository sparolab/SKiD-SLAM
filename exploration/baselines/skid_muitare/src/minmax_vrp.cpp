// minmax_vrp: the routing problem of MUI-TARE's planner after the merge (RA-L Eq. 4): one open route per robot through
// all exploring subspaces such that the longest route is as short as can be. The paper names "heuristic methods" and
// no software; this is or-tools' routing library (the one upstream TARE bundles), set up as public M-TARE sets up its
// own vehicle routing: one vehicle per robot with its own start, a "Distance" dimension with a global span cost so
// that the longest route counts first, parallel cheapest insertion, guided local search, a time limit.
//
// No ROS. Problems are read from standard input and answered on standard output until the input ends:
//   in:  K N MS F          K robots, N nodes (the K starts first, then the targets), time limit in ms, F pairs
//        N rows of N numbers: metres from node i to node j; a negative number = no way
//        F rows "robot node": that node is on no route of that robot (not in the paper: a subspace the robot's own
//        navigation gave up on)
//   out: "OK" and K lines "count index index ..." (the targets of robot k in order, as node numbers), or "NONE"
//        (no set of routes without a missing way was found)
#include <cmath>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

#include "absl/time/time.h"
#include "ortools/constraint_solver/routing.h"
#include "ortools/constraint_solver/routing_enums.pb.h"
#include "ortools/constraint_solver/routing_index_manager.h"
#include "ortools/constraint_solver/routing_parameters.h"

using namespace operations_research;

namespace
{
const int64_t kNoWay = 10000000;  // decimetres: 1000 km, more than any route here

bool Solve(int k, int n, int ms, const std::vector<std::vector<int64_t>>& cost,
           const std::vector<std::pair<int, int>>& forbidden, std::vector<std::vector<int>>& routes)
{
  std::vector<RoutingIndexManager::NodeIndex> starts, ends;
  for (int v = 0; v < k; v++)
  {
    starts.push_back(RoutingIndexManager::NodeIndex(v));
    ends.push_back(RoutingIndexManager::NodeIndex(n));  // one free end for all: the routes are open
  }
  RoutingIndexManager manager(n + 1, k, starts, ends);
  RoutingModel routing(manager);
  const int transit = routing.RegisterTransitCallback([&](int64_t from, int64_t to) -> int64_t {
    const int i = manager.IndexToNode(from).value();
    const int j = manager.IndexToNode(to).value();
    return (i == n || j == n) ? 0 : cost[i][j];
  });
  routing.SetArcCostEvaluatorOfAllVehicles(transit);
  routing.AddDimension(transit, 0, kNoWay * (n + 1), true, "Distance");
  routing.GetMutableDimension("Distance")->SetGlobalSpanCostCoefficient(100);
  for (const auto& pair : forbidden)
  {
    routing.VehicleVar(manager.NodeToIndex(RoutingIndexManager::NodeIndex(pair.second)))->RemoveValue(pair.first);
  }
  RoutingSearchParameters parameters = DefaultRoutingSearchParameters();
  parameters.set_first_solution_strategy(FirstSolutionStrategy::PARALLEL_CHEAPEST_INSERTION);
  parameters.set_local_search_metaheuristic(LocalSearchMetaheuristic::GUIDED_LOCAL_SEARCH);
  // the time limit as a search monitor: the limit of the parameters is a protobuf type the bundled library does not
  // give to its users
  routing.AddSearchMonitor(routing.solver()->MakeTimeLimit(absl::Milliseconds(ms)));
  const Assignment* solution = routing.SolveWithParameters(parameters);
  if (solution == nullptr)
  {
    return false;
  }
  routes.assign(k, std::vector<int>());
  for (int v = 0; v < k; v++)
  {
    int64_t index = routing.Start(v);
    int before = manager.IndexToNode(index).value();
    index = solution->Value(routing.NextVar(index));
    while (!routing.IsEnd(index))
    {
      const int node = manager.IndexToNode(index).value();
      if (cost[before][node] >= kNoWay)
      {
        return false;
      }
      routes[v].push_back(node);
      before = node;
      index = solution->Value(routing.NextVar(index));
    }
  }
  return true;
}
}  // namespace

int main()
{
  int k, n, ms, f;
  while (std::cin >> k >> n >> ms >> f)
  {
    std::vector<std::vector<int64_t>> cost(n, std::vector<int64_t>(n, 0));
    for (int i = 0; i < n; i++)
    {
      for (int j = 0; j < n; j++)
      {
        double metres;
        std::cin >> metres;
        cost[i][j] = metres < 0 ? kNoWay : static_cast<int64_t>(std::llround(metres * 10.0));
      }
    }
    std::vector<std::pair<int, int>> forbidden;
    bool sane = true;
    for (int i = 0; i < f; i++)
    {
      int robot, node;
      std::cin >> robot >> node;
      sane = sane && robot >= 0 && robot < k && node >= k && node < n;
      forbidden.emplace_back(robot, node);
    }
    std::vector<std::vector<int>> routes;
    if (k < 1 || n < k || !std::cin || !sane || !Solve(k, n, ms, cost, forbidden, routes))
    {
      std::cout << "NONE" << std::endl;
      continue;
    }
    std::cout << "OK\n";
    for (const auto& route : routes)
    {
      std::cout << route.size();
      for (int node : route)
      {
        std::cout << ' ' << node;
      }
      std::cout << '\n';
    }
    std::cout << std::flush;
  }
  return 0;
}
