#include "kmp-deps.h"
#include <iostream>
#include <unordered_set>
#include <vector>

class TaskDependencySimulator {
  std::vector<std::pair<kmp_task_t, std::vector<kmp_depend_info_t>>> task_dep_map;
  std::vector<kmp_depnode_t *> depnodes;
  kmp_dephash_t *hash;

public:
  void add_task_dep(const std::string &task_name, kmp_depend_info_t dep_info) {
    // std::cout << "Adding dep for task " << task_name << " dep at addr "
    //           << dep_info.base_addr << "\n";
    int idx = -1;
    for (int i = 0; i < task_dep_map.size(); i++) {
      if (task_dep_map[i].first.task_name == task_name) {
        idx = i;
        break;
      }
    }
    if (idx == -1) {
      task_dep_map.push_back(std::make_pair(
         kmp_task_t{task_name}, std::vector<kmp_depend_info_t>{}));
      idx = task_dep_map.size() - 1;
    }
    task_dep_map[idx].second.push_back(dep_info);
    std::vector<kmp_depend_info_t> &deps = task_dep_map[idx].second;
  }

  void add_task_in_dep(const std::string &task_name, kmp_intptr_t addr) {
    kmp_depend_info_t info;
    info.base_addr = addr;
    info.len = 1;
    info.flag = KMP_DEP_IN;
    add_task_dep(task_name, info);
  }

  void add_task_out_dep(const std::string &task_name, kmp_intptr_t addr) {
    kmp_depend_info_t info;
    info.base_addr = addr;
    info.len = 1;
    info.flag = KMP_DEP_OUT;
    add_task_dep(task_name, info);
  }

  void build_dependency_graph() {
    for (auto &[task, deps] : task_dep_map) {
      std::cout << "Task " << task.task_name << ": \n";
      for (const auto &dep : deps) {
        if (dep.flag == KMP_DEP_IN) {
          std::cout << "  IN dep at addr " << dep.base_addr << "\n";
        } else if (dep.flag == KMP_DEP_OUT) {
          std::cout << "  OUT dep at addr " << dep.base_addr << "\n";
        }
      }

      auto node = static_cast<kmp_depnode_t *>(malloc(sizeof(kmp_depnode_t)));
      depnodes.push_back(node);
      __kmp_init_node(node, false);
      __kmp_check_deps(node, &task, &hash, NO_DEP_BARRIER, deps.size(), deps.data(), 0,
                       nullptr);
      // TODO: release hash
    }
  }

  ~TaskDependencySimulator() {
    for (kmp_depnode_t *node : depnodes) {
      free(node);
    }
  }

  TaskDependencySimulator() {
    hash = __kmp_dephash_create();
  }

  std::unordered_set<std::string> paths;
  auto traverse_dependency_graph() -> std::unordered_set<std::string> {
    for (const auto *node : depnodes) {
      __traverse_inner(node);
    }
    return paths;
  }

  void __traverse_inner(const kmp_depnode_t *node) {
    const std::string &node_name = node->dn.task->task_name;
    // std::cout << "visiting: " << node_name << "\n";
    auto *successor = node->dn.successors;
    std::vector<std::string> successor_names;
    while (successor != nullptr) {
      const std::string &successor_name = successor->node->dn.task->task_name;
      successor_names.push_back(successor_name);
      paths.insert(node_name + "->" + successor_name);
      std::cout << node_name + "->" + successor_name << "\n";
      successor = successor->next;
    }
    std::cout << node_name << ": [";
    for (auto &name : successor_names) {
      std::cout << name << " ";
    }
    std::cout << "]\n";
  }

};

int main() {

  // int dummy[100];
  std::cout << "Starting Task Dependency Simulation\n";
  TaskDependencySimulator simulator;
  simulator.add_task_in_dep("E", 1);
  simulator.add_task_in_dep("F", 1);
  simulator.add_task_in_dep("G", 1);

  simulator.add_task_out_dep("A", 1);
  simulator.add_task_out_dep("B", 1);
  simulator.add_task_out_dep("C", 1);
  simulator.add_task_out_dep("D", 1);



  simulator.build_dependency_graph();

  std::unordered_set<std::string> paths = simulator.traverse_dependency_graph();
  for (const auto &path : paths) {
    // std::cout << path << "\n";
  }

  return 0;
}