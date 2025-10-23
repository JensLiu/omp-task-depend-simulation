//
// Created by jens on 22/10/2025.
//
#include "kmp-deps.h"
#include <assert.h>
#include <cstdlib>
// #include <stdio.h>

template<bool filter>
kmp_int32 __kmp_process_deps(kmp_depnode_t *node, kmp_dephash **hash, bool dep_barrier,
                             kmp_int32 ndeps, kmp_depend_info_t *dep_list);

size_t __kmp_dephash_hash(kmp_intptr_t addr, size_t hsize);

kmp_dephash_t *__kmp_dephash_extend(kmp_dephash_t *current_dephash);

void __kmp_node_deref(kmp_depnode_t *node);

kmp_dephash_entry *__kmp_dephash_find(kmp_dephash **hash, kmp_intptr_t addr);

void __kmp_depnode_list_free(kmp_depnode_list *list);

kmp_int32 __kmp_depnode_link_successor(kmp_depnode_t *source,
                                       kmp_depnode_t *sink);

kmp_int32 __kmp_depnode_link_successor(kmp_depnode_t *node,
                                       kmp_depnode_list_t *plist);

kmp_depnode_list_t *__kmp_add_node(kmp_depnode_list_t *list,
                                   kmp_depnode_t *node);

kmp_depnode_t *__kmp_node_ref(kmp_depnode_t *node);

kmp_dephash_t *__kmp_dephash_create();

bool __kmp_check_deps(kmp_depnode_t *node, kmp_task_t *task,
                      kmp_dephash_t **hash,
                      bool dep_barrier,
                      kmp_int32 ndeps, kmp_depend_info_t *dep_list,
                      kmp_int32 ndeps_noalias,
                      kmp_depend_info_t *noalias_dep_list) {
    int i, n_mtxs = 0, dep_all = 0;

    // Filter deps in dep_list
    // TODO: Different algorithm for large dep_list ( > 10 ? )
    for (i = 0; i < ndeps; i++) {
        if (dep_list[i].base_addr != 0 &&
            dep_list[i].base_addr != (kmp_intptr_t) KMP_SIZE_T_MAX) {
            assert(
                dep_list[i].flag == KMP_DEP_IN || dep_list[i].flag == KMP_DEP_OUT ||
                dep_list[i].flag == KMP_DEP_INOUT ||
                dep_list[i].flag == KMP_DEP_MTX || dep_list[i].flag == KMP_DEP_SET);
            for (int j = i + 1; j < ndeps; j++) {
                if (dep_list[i].base_addr == dep_list[j].base_addr) {
                    if (dep_list[i].flag != dep_list[j].flag) {
                        // two different dependences on same address work identical to OUT
                        dep_list[i].flag = KMP_DEP_OUT;
                    }
                    dep_list[j].base_addr = 0; // Mark j element as void
                }
            }
            if (dep_list[i].flag == KMP_DEP_MTX) {
                // limit number of mtx deps to MAX_MTX_DEPS per node
                if (n_mtxs < MAX_MTX_DEPS && task != NULL) {
                    ++n_mtxs;
                } else {
                    dep_list[i].flag = KMP_DEP_OUT; // downgrade mutexinoutset to inout
                }
            }
        } else if (dep_list[i].flag == KMP_DEP_ALL ||
                   dep_list[i].base_addr == (kmp_intptr_t) KMP_SIZE_T_MAX) {
            // omp_all_memory dependence can be marked by compiler by either
            // (addr=0 && flag=0x80) (flag KMP_DEP_ALL), or (addr=-1).
            // omp_all_memory overrides all other dependences if any
            dep_all = 1;
            break;
        }
    }

    // doesn't need to be atomic as no other thread is going to be accessing this
    // node just yet.
    // npredecessors is set -1 to ensure that none of the releasing tasks queues
    // this task before we have finished processing all the dependences
    node->dn.npredecessors = -1;

    // used to pack all npredecessors additions into a single atomic operation at
    // the end
    int npredecessors;
    printf("Processing deps for task: %s\n", task->task_name.c_str());

    if (!dep_all) {
        // regular dependences
        npredecessors =
                __kmp_process_deps<true>(node, hash, dep_barrier, ndeps, dep_list);
        npredecessors += __kmp_process_deps<false>(node, hash, dep_barrier, ndeps_noalias,
                                                   noalias_dep_list);
    } else {
        // omp_all_memory dependence
        // npredecessors = __kmp_process_dep_all(gtid, node, *hash, dep_barrier,
        // task);
        assert(false && "omp_all_memory dependence ignored in this simulation");
    }

    node->dn.task = task;
    //   KMP_MB();

    // Account for our initial fake value
    npredecessors++;

    // Update predecessors and obtain current value to check if there are still
    // any outstanding dependences (some tasks may have finished while we
    // processed the dependences)
    npredecessors =
            node->dn.npredecessors.fetch_add(npredecessors) + npredecessors;

    //   printf("__kmp_check_deps: T#%d found %d predecessors for task %p \n",
    //          gtid, npredecessors, taskdata);

    // beyond this point the task could be queued (and executed) by a releasing
    // task...
    return npredecessors > 0 ? true : false;
}

template<bool filter>
kmp_int32 __kmp_process_deps(kmp_depnode_t *node, kmp_dephash **hash, bool dep_barrier,
                             kmp_int32 ndeps, kmp_depend_info_t *dep_list) {
    kmp_int32 npredecessors = 0;

    for (kmp_int32 i = 0; i < ndeps; i++) {
        const kmp_depend_info_t *dep = &dep_list[i];

        if (filter && dep->base_addr == 0)
            continue; // skip filtered entries

        kmp_dephash_entry_t *info = __kmp_dephash_find(hash, dep->base_addr);
        kmp_depnode_t *last_out = info->last_out;
        kmp_depnode_list_t *last_set = info->last_set;
        kmp_depnode_list_t *prev_set = info->prev_set;

        if (dep->flags.out) {
            // out or inout --> clean lists if any
            if (last_set) {
                npredecessors += __kmp_depnode_link_successor(node, last_set);
                __kmp_depnode_list_free(last_set);
                __kmp_depnode_list_free(prev_set);
                info->last_set = NULL;
                info->prev_set = NULL;
                info->last_flag = 0; // no sets in this dephash entry
            } else {
                npredecessors += __kmp_depnode_link_successor(node, last_out);
            }
            __kmp_node_deref(last_out);
            if (!dep_barrier) {
                info->last_out = __kmp_node_ref(node);
            } else {
                // if this is a sync point in the serial sequence, then the previous
                // outputs are guaranteed to be completed after the execution of this
                // task so the previous output nodes can be cleared.
                info->last_out = NULL;
            }
        } else {
            // either IN or MTX or SET
            if (info->last_flag == 0 || info->last_flag == dep->flag) {
                // last_set either didn't exist or of same dep kind
                // link node as successor of the last_out if any
                npredecessors += __kmp_depnode_link_successor(node, last_out);
                // link node as successor of all nodes in the prev_set if any
                npredecessors += __kmp_depnode_link_successor(node, prev_set);
                if (dep_barrier) {
                    // clean last_out and prev_set if any; don't touch last_set
                    __kmp_node_deref(last_out);
                    info->last_out = NULL;
                    __kmp_depnode_list_free(prev_set);
                    info->prev_set = NULL;
                }
            } else {
                // last_set is of different dep kind, make it prev_set
                // link node as successor of all nodes in the last_set
                npredecessors += __kmp_depnode_link_successor(node, last_set);
                // clean last_out if any
                __kmp_node_deref(last_out);
                info->last_out = NULL;
                // clean prev_set if any
                __kmp_depnode_list_free(prev_set);
                if (!dep_barrier) {
                    // move last_set to prev_set, new last_set will be allocated
                    info->prev_set = last_set;
                } else {
                    info->prev_set = NULL;
                    info->last_flag = 0;
                }
                info->last_set = NULL;
            }
            // for dep_barrier last_flag value should remain:
            // 0 if last_set is empty, unchanged otherwise
            if (!dep_barrier) {
                info->last_flag = dep->flag; // store dep kind of the last_set
                info->last_set = __kmp_add_node(info->last_set, node);
            }
            // check if we are processing MTX dependency
            if (dep->flag == KMP_DEP_MTX) {
                assert(false); // mutexinoutset dependencies ignored in this simulation
                //   if (info->mtx_lock == NULL) {
                //     info->mtx_lock = (kmp_lock_t *)malloc(sizeof(kmp_lock_t));
                //     __kmp_init_lock(info->mtx_lock);
                //   }
                //   assert(node->dn.mtx_num_locks < MAX_MTX_DEPS);
                //   kmp_int32 m;
                //   // Save lock in node's array
                //   for (m = 0; m < MAX_MTX_DEPS; ++m) {
                //     // sort pointers in decreasing order to avoid potential livelock
                //     if (node->dn.mtx_locks[m] < info->mtx_lock) {
                //       assert(!node->dn.mtx_locks[node->dn.mtx_num_locks]);
                //       for (int n = node->dn.mtx_num_locks; n > m; --n) {
                //         // shift right all lesser non-NULL pointers
                //         assert(node->dn.mtx_locks[n - 1] != NULL);
                //         node->dn.mtx_locks[n] = node->dn.mtx_locks[n - 1];
                //       }
                //       node->dn.mtx_locks[m] = info->mtx_lock;
                //       break;
                //     }
                //   }
                //   assert(m < MAX_MTX_DEPS); // must break from loop
                //   node->dn.mtx_num_locks++;
            }
        }
    }

    return npredecessors;
}

// accessories
const size_t MAX_GEN = 8;
size_t sizes[] = {997, 2003, 4001, 8191, 16001, 32003, 64007, 131071, 270029};

size_t __kmp_dephash_hash(kmp_intptr_t addr, size_t hsize) {
    // TODO alternate to try: set = (((Addr64)(addrUsefulBits * 9.618)) %
    // m_num_sets );
    return ((addr >> 6) ^ (addr >> 2)) % hsize;
}

kmp_dephash_t *__kmp_dephash_extend(kmp_dephash_t *current_dephash) {
    kmp_dephash_t *h;

    size_t gen = current_dephash->generation + 1;
    if (gen >= MAX_GEN)
        return current_dephash;
    size_t new_size = sizes[gen];

    size_t size_to_allocate =
            new_size * sizeof(kmp_dephash_entry_t *) + sizeof(kmp_dephash_t);

    h = (kmp_dephash_t *) malloc(size_to_allocate);

    h->size = new_size;
    h->nelements = current_dephash->nelements;
    h->buckets = (kmp_dephash_entry **) (h + 1);
    h->generation = gen;
    h->nconflicts = 0;
    h->last_all = current_dephash->last_all;

    // make sure buckets are properly initialized
    for (size_t i = 0; i < new_size; i++) {
        h->buckets[i] = NULL;
    }

    // insert existing elements in the new table
    for (size_t i = 0; i < current_dephash->size; i++) {
        kmp_dephash_entry_t *next, *entry;
        for (entry = current_dephash->buckets[i]; entry; entry = next) {
            next = entry->next_in_bucket;
            // Compute the new hash using the new size, and insert the entry in
            // the new bucket.
            size_t new_bucket = __kmp_dephash_hash(entry->addr, h->size);
            entry->next_in_bucket = h->buckets[new_bucket];
            if (entry->next_in_bucket) {
                h->nconflicts++;
            }
            h->buckets[new_bucket] = entry;
        }
    }

    // Free old hash table
    free(current_dephash);

    return h;
}

kmp_depnode_t *__kmp_node_ref(kmp_depnode_t *node) {
    KMP_ATOMIC_ADD(&node->dn.nrefs, 2);
    return node;
}

kmp_depnode_list_t *__kmp_add_node(kmp_depnode_list_t *list,
                                   kmp_depnode_t *node) {
    kmp_depnode_list_t *new_head;

    new_head = (kmp_depnode_list_t *) malloc(sizeof(kmp_depnode_list_t));

    new_head->node = __kmp_node_ref(node);
    new_head->next = list;

    return new_head;
}

kmp_int32 __kmp_depnode_link_successor(kmp_depnode_t *node,
                                       kmp_depnode_list_t *plist) {
    if (!plist)
        return 0;
    kmp_int32 npredecessors = 0;
    // link node as successor of list elements
    for (kmp_depnode_list_t *p = plist; p; p = p->next) {
        kmp_depnode_t *dep = p->node;
        if (dep->dn.task) {
            if (dep->dn.task) {
                if (!dep->dn.successors || dep->dn.successors->node != node) {
                    dep->dn.successors = __kmp_add_node(dep->dn.successors, node);
                    npredecessors++;
                }
            }
        }
    }
    return npredecessors;
}

void __kmp_node_deref(kmp_depnode_t *node) {
    if (!node)
        return;

    kmp_int32 n = KMP_ATOMIC_SUB(&node->dn.nrefs, 2) - 2;
    assert(n >= 0);
    if ((n & ~1) == 0) {
        // These two assertions are somewhat redundant.  The first is intended to
        // detect if we are trying to free a depnode on the stack.
        assert((node->dn.nrefs & 1) == 0);
        assert(node->dn.nrefs == 0);
        free(node);
    }
}

kmp_dephash_entry *__kmp_dephash_find(kmp_dephash_t **hash, kmp_intptr_t addr) {
    kmp_dephash_t *h = *hash;
    if (h->nelements != 0 && h->nconflicts / h->size >= 1) {
        *hash = __kmp_dephash_extend(h);
        h = *hash;
    }
    size_t bucket = __kmp_dephash_hash(addr, h->size);

    kmp_dephash_entry_t *entry;
    for (entry = h->buckets[bucket]; entry; entry = entry->next_in_bucket)
        if (entry->addr == addr)
            break;

    if (entry == NULL) {
        // create entry. This is only done by one thread so no locking required
        entry = (kmp_dephash_entry_t *) malloc(sizeof(kmp_dephash_entry_t));
        entry->addr = addr;
        if (!h->last_all) // no predecessor task with omp_all_memory dependence
            entry->last_out = NULL;
        else // else link the omp_all_memory depnode to the new entry
            entry->last_out = __kmp_node_ref(h->last_all);
        entry->last_set = NULL;
        entry->prev_set = NULL;
        entry->last_flag = 0;
        entry->mtx_lock = NULL;
        entry->next_in_bucket = h->buckets[bucket];
        h->buckets[bucket] = entry;
        h->nelements++;
        if (entry->next_in_bucket)
            h->nconflicts++;
    }
    return entry;
}

void __kmp_depnode_list_free(kmp_depnode_list *list) {
    kmp_depnode_list *next;

    for (; list; list = next) {
        next = list->next;

        __kmp_node_deref(list->node);

        free(list);
    }
}

kmp_int32 __kmp_depnode_link_successor(kmp_depnode_t *source,
                                       kmp_depnode_t *sink) {
    if (!sink)
        return 0;
    kmp_int32 npredecessors = 0;

    if (sink->dn.task) {
        // synchronously add source to sink' list of successors
        if (sink->dn.task) {
            if (!sink->dn.successors || sink->dn.successors->node != source) {
                sink->dn.successors = __kmp_add_node(sink->dn.successors, source);
                npredecessors++;
            }
        }
    }
    return npredecessors;
}

enum { KMP_DEPHASH_OTHER_SIZE = 97, KMP_DEPHASH_MASTER_SIZE = 997 };

kmp_dephash_t *__kmp_dephash_create() {
    kmp_dephash_t *h;

    size_t h_size;

    // if (current_task->td_flags.tasktype == TASK_IMPLICIT)
    //   h_size = KMP_DEPHASH_MASTER_SIZE;
    // else
    h_size = KMP_DEPHASH_OTHER_SIZE;

    size_t size = h_size * sizeof(kmp_dephash_entry_t *) + sizeof(kmp_dephash_t);
    h = (kmp_dephash_t *) malloc(size);
    h->size = h_size;

    h->generation = 0;
    h->nelements = 0;
    h->nconflicts = 0;
    h->buckets = (kmp_dephash_entry **) (h + 1);
    h->last_all = NULL;

    for (size_t i = 0; i < h_size; i++)
        h->buckets[i] = 0;

    return h;
}

void __kmp_init_ticket_lock(kmp_ticket_lock_t *lck) {
    lck->lk.location = NULL;
    lck->lk.self = lck;
    std::atomic_store_explicit(&lck->lk.next_ticket, 0U,
                               std::memory_order_relaxed);
    std::atomic_store_explicit(&lck->lk.now_serving, 0U,
                               std::memory_order_relaxed);
    std::atomic_store_explicit(
        &lck->lk.owner_id, 0,
        std::memory_order_relaxed); // no thread owns the lock.
    std::atomic_store_explicit(
        &lck->lk.depth_locked, -1,
        std::memory_order_relaxed); // -1 => not a nested lock.
    std::atomic_store_explicit(&lck->lk.initialized, true,
                               std::memory_order_release);
}

void __kmp_init_lock(kmp_lock_t *lck) {
    __kmp_init_ticket_lock(lck);
}

void __kmp_init_node(kmp_depnode_t *node, bool on_stack) {
    node->dn.successors = NULL;
    node->dn.task = NULL; // will point to the right task
    // once dependences have been processed
    for (int i = 0; i < MAX_MTX_DEPS; ++i)
        node->dn.mtx_locks[i] = NULL;
    node->dn.mtx_num_locks = 0;
    __kmp_init_lock(&node->dn.lock);
    // Init creates the first reference.  Bit 0 indicates that this node
    // resides on the stack.  The refcount is incremented and decremented in
    // steps of two, maintaining use of even numbers for heap nodes and odd
    // numbers for stack nodes.
    KMP_ATOMIC_ST_RLX(&node->dn.nrefs, on_stack ? 3 : 2);
#ifdef KMP_SUPPORT_GRAPH_OUTPUT
    node->dn.id = KMP_ATOMIC_INC(&kmp_node_id_seed);
#endif
#if USE_ITT_BUILD && USE_ITT_NOTIFY
    __itt_sync_create(node, "OMP task dep node", NULL, 0);
#endif
}
