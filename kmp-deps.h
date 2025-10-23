//
// Created by jens on 22/10/2025.
//

#ifndef OMP_TASK_DEPENDENCY_SIMULATION_KMP_DEPS_H
#define OMP_TASK_DEPENDENCY_SIMULATION_KMP_DEPS_H
#include "kmp-commons.h"
#include <string>

// --------------------------- Structure for OpenMP task
// ---------------------------
typedef struct kmp_task { /* GEH: Shouldn't this be aligned somehow? */
  // void *shareds;          /**< pointer to block of pointers to shared vars   */
  // kmp_routine_entry_t
  //     routine;       /**< pointer to routine to call for executing task */
  // kmp_int32 part_id; /**< part id for the task                          */
  // kmp_cmplrdata_t
  //     data1; /* Two known optional additions: destructors and priority */
  // kmp_cmplrdata_t data2; /* Process destructors first, priority second */
  // /* future data */
  // /*  private vars  */
  std::string task_name; // for simulation, we only need a name
} kmp_task_t;

// ----------------------- Structure for OpenMP depend info
// ------------------------
typedef struct kmp_depend_info {
  kmp_intptr_t base_addr;
  size_t len;
  union {
    kmp_uint8 flag; // flag as an unsigned char
    struct {        // flag as a set of 8 bits
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
      /* Same fields as in the #else branch, but in reverse order */
      unsigned all : 1;
      unsigned unused : 3;
      unsigned set : 1;
      unsigned mtx : 1;
      unsigned out : 1;
      unsigned in : 1;
#else
      unsigned in : 1;
      unsigned out : 1;
      unsigned mtx : 1;
      unsigned set : 1;
      unsigned unused : 3;
      unsigned all : 1;
#endif
    } flags;
  };
} kmp_depend_info_t;

// macros for checking dep flag as an integer
#define KMP_DEP_IN 0x1
#define KMP_DEP_OUT 0x2
#define KMP_DEP_INOUT 0x3
#define KMP_DEP_MTX 0x4
#define KMP_DEP_SET 0x8
#define KMP_DEP_ALL 0x80

// ----------------------- Structure for OpenMP depend node
// ------------------------ Max number of mutexinoutset dependencies per node
typedef union kmp_depnode kmp_depnode_t;
typedef struct kmp_depnode_list kmp_depnode_list_t;
typedef struct kmp_dephash_entry kmp_dephash_entry_t;

// Internal structures to work with task dependencies:
struct kmp_depnode_list {
  kmp_depnode_t *node;
  kmp_depnode_list_t *next;
};

#define MAX_MTX_DEPS 4

typedef struct kmp_base_depnode {
  kmp_depnode_list_t *successors; /* used under lock */
  kmp_task_t *task; /* non-NULL if depnode is active, used under lock */
  kmp_lock_t *mtx_locks[MAX_MTX_DEPS]; /* lock mutexinoutset dependent tasks */
  kmp_int32 mtx_num_locks;             /* number of locks in mtx_locks array */
  kmp_lock_t lock; /* guards shared fields: task, successors */
#if KMP_SUPPORT_GRAPH_OUTPUT
  kmp_uint32 id;
#endif
  std::atomic<kmp_int32> npredecessors;
  std::atomic<kmp_int32> nrefs;
} kmp_base_depnode_t;

union KMP_ALIGN_CACHE kmp_depnode {
  double dn_align; /* use worst case alignment */
  char dn_pad[KMP_PAD(kmp_base_depnode_t, CACHE_LINE)];
  kmp_base_depnode_t dn;
};

// ----------------------- Structure for OpenMP depend hash
// ------------------------
struct kmp_dephash_entry {
  kmp_intptr_t addr;
  kmp_depnode_t *last_out;
  kmp_depnode_list_t *last_set;
  kmp_depnode_list_t *prev_set;
  kmp_uint8 last_flag;
  kmp_lock_t *mtx_lock; /* is referenced by depnodes w/mutexinoutset dep */
  kmp_dephash_entry_t *next_in_bucket;
};

typedef struct kmp_dephash {
  kmp_dephash_entry_t **buckets;
  size_t size;
  kmp_depnode_t *last_all;
  size_t generation;
  kmp_uint32 nelements;
  kmp_uint32 nconflicts;
} kmp_dephash_t;

bool __kmp_check_deps(kmp_depnode_t *node, kmp_task_t *task,
  kmp_dephash_t **hash, bool dep_barrier,
  kmp_int32 ndeps, kmp_depend_info_t *dep_list,
  kmp_int32 ndeps_noalias,
  kmp_depend_info_t *noalias_dep_list);

kmp_dephash_t *__kmp_dephash_create();

void __kmp_init_node(kmp_depnode_t *node, bool on_stack);

#define NO_DEP_BARRIER (false)
#define DEP_BARRIER (true)
#endif //OMP_TASK_DEPENDENCY_SIMULATION_KMP_DEPS_H