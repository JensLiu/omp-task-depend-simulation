#include "kmp-deps.h"
#include <iostream>
#include <set>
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

  void add_task_in_dep(const std::string &task_name, void *addr) {
    kmp_depend_info_t info;
    info.base_addr = reinterpret_cast<kmp_intptr_t>(addr);
    info.len = 1;
    info.flag = KMP_DEP_IN;
    add_task_dep(task_name, info);
  }

  void add_task_out_dep(const std::string &task_name, void *addr) {
    kmp_depend_info_t info;
    info.base_addr = reinterpret_cast<kmp_intptr_t>(addr);
    info.len = 1;
    info.flag = KMP_DEP_OUT;
    add_task_dep(task_name, info);
  }

  void add_task_inout_dep(const std::string &task_name, void *addr) {
    kmp_depend_info_t info;
    info.base_addr = reinterpret_cast<kmp_intptr_t>(addr);
    info.len = 1;
    info.flag = KMP_DEP_INOUT;
    add_task_dep(task_name, info);
  }

  void build_dependency_graph() {
    for (auto &[task, deps] : task_dep_map) {
      // std::cout << "Task " << task.task_name << ": \n";
      // for (const auto &dep : deps) {
      //   if (dep.flag == KMP_DEP_IN) {
      //     std::cout << "  IN dep at addr " << dep.base_addr << "\n";
      //   } else if (dep.flag == KMP_DEP_OUT) {
      //     std::cout << "  OUT dep at addr " << dep.base_addr << "\n";
      //   } else if (dep.flag == KMP_DEP_INOUT) {
      //     std::cout << "  INOUT dep at addr " << dep.base_addr << "\n";
      //   }
      // }

      auto node = static_cast<kmp_depnode_t *>(malloc(sizeof(kmp_depnode_t)));
      depnodes.push_back(node);
      __kmp_init_node(node, false);
      __kmp_check_deps(node, &task, &hash, NO_DEP_BARRIER, deps.size(), deps.data(), 0,
                       nullptr);
    }
  }

  ~TaskDependencySimulator() {
    for (kmp_depnode_t *node : depnodes) {
      free(node);
    }
    // TODO: release hash
  }

  TaskDependencySimulator() {
    hash = __kmp_dephash_create();
    // paths = std::set<std::pair<std::string, std::string>>();
  }

  std::set<std::pair<std::string, std::string>> paths;
  auto traverse_dependency_graph() -> std::set<std::pair<std::string, std::string>> {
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
      paths.insert({node_name, successor_name});
      // std::cout << node_name + "->" + successor_name << "\n";
      successor = successor->next;
    }
    // std::cout << node_name << ": [";
    // for (auto &name : successor_names) {
    //   std::cout << name << " ";
    // }
    // std::cout << "]\n";
  }

  // Write paths (edge list) to a Graphviz DOT file
  static void __write_dot(const std::string &filename, const std::set<std::pair<std::string, std::string>> &paths) {
    FILE *f = fopen(filename.c_str(), "w");
    if (!f) {
      std::cerr << "Failed to open " << filename << " for writing\n";
      return;
    }
    fprintf(f, "digraph G {\n");
    // optional: make layout stable by sorting nodes (set already ordered but we'll print edges)
    for (const auto &e : paths) {
      // escape quotes in node names if any
      std::string a = e.first;
      std::string b = e.second;
      // simple escape for '"' and '\\'
      auto escape = [](const std::string &s) {
        std::string out;
        out.reserve(s.size());
        for (char c : s) {
          if (c == '"' || c == '\\') { out.push_back('\\'); }
          out.push_back(c);
        }
        return out;
      };
      std::string ea = escape(a);
      std::string eb = escape(b);
      fprintf(f, "  \"%s\" -> \"%s\";\n", ea.c_str(), eb.c_str());
    }
    fprintf(f, "}\n");
    fclose(f);
    std::cout << "Wrote DOT file: " << filename << "\n";
  }

  void write_dot(const std::string &filename) {
    const auto edges = traverse_dependency_graph();
    __write_dot(filename, edges);
  }

};



// ------------------------------------------ simulation code ----------------------------------------------------------
#define lowerb(id, p, n)  ( id * (n/p) + (id < (n%p) ? id : n%p) )
#define numElem(id, p, n) ( (n/p) + (id < (n%p)) )
#define upperb(id, p, n)  ( lowerb(id, p, n) + numElem(id, p, n) - 1 )

int u[1024];

void simulate_gauss_seidel_with_block_indices(TaskDependencySimulator &simulator,
  const int nblocksi, const int nblocksj) {

  for (int blocki=0; blocki<nblocksi; ++blocki) {
    for (int blockj=0; blockj<nblocksj; ++blockj) {
// #pragma omp task \
//      depend(in : u[(blocki-1) * nblocksj + blockj], \
//                  u[blocki * nblocksj + (blockj-1)]) \
//      depend(out: u[blocki * nblocksj + blockj])
      std::string task_name = "block_" + std::to_string(blocki) + "_" + std::to_string(blockj);
      // IN
      simulator.add_task_in_dep(task_name, &u[(blocki-1) * nblocksj + blockj]);
      simulator.add_task_in_dep(task_name, &u[blocki * nblocksj + (blockj-1)]);
      // OUT: use inout because this task may be depended on later tasks
      simulator.add_task_inout_dep(task_name, &u[blocki * nblocksj + blockj]);
    }
  }
}

void simulate_gauss_sadeil_with_element_indices(TaskDependencySimulator &simulator,
  const int nblocksi, const int nblocksj, const int sizex, const int sizey) {
  for (int blocki=0; blocki<nblocksi; ++blocki) {
    int i_start = lowerb(blocki, nblocksi, sizex);
    int i_end = upperb(blocki, nblocksi, sizex);
    for (int blockj=0; blockj<nblocksj; ++blockj) {
      int j_start = lowerb(blockj, nblocksj, sizey);
      int j_end = upperb(blockj, nblocksj, sizey);
// #pragma omp task \
//       depend(in : u[i_start * sizey + j_start - 1], \
//       u[(i_start - 1) * sizey + j_start]) \
//       depend(out : u[i_end * sizey + j_start], \
//                    u[i_start * sizey + j_end])
      std::string task_name = "block_" + std::to_string(blocki) + "_" + std::to_string(blockj);
      // IN
      simulator.add_task_in_dep(task_name, &u[i_start * sizey + j_start - 1]);
      simulator.add_task_in_dep(task_name, &u[(i_start - 1) * sizey + j_start]);
      // OUT: use inout because this task may be depended on later tasks
      simulator.add_task_inout_dep(task_name, &u[i_end * sizey + j_start]);
      simulator.add_task_inout_dep(task_name, &u[i_start * sizey + j_end]);
    }
  }
}

int main() {
  const int nblocksi = 5;
  const int nblocksj = 5;
  const int sizex = 20;
  const int sizey = 20;
  {
    TaskDependencySimulator simulator;
    simulate_gauss_seidel_with_block_indices(simulator, nblocksi, nblocksj);
    simulator.build_dependency_graph();
    simulator.write_dot("block.dot");
  }

  {
    TaskDependencySimulator simulator;
    simulate_gauss_sadeil_with_element_indices(simulator, nblocksi, nblocksj, sizex, sizey);
    simulator.build_dependency_graph();
    simulator.write_dot("elem.dot");
  }

  return 0;
}