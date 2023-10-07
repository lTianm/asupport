#ifndef BVH_TOP_DOWN_BUILDER_HPP
#define BVH_TOP_DOWN_BUILDER_HPP

#include <stack>
#include <cassert>
#include <omp.h>
#include <iostream>
namespace bvh {

/// Base class for top-down build tasks.
class TopDownBuildTask {
protected:
    struct WorkItem {
        size_t node_index;
        size_t begin;
        size_t end;
        size_t depth;

        WorkItem() = default;
        WorkItem(size_t node_index, size_t begin, size_t end, size_t depth)
            : node_index(node_index), begin(begin), end(end), depth(depth)
        {}

        size_t work_size() const { return end - begin; }
    };
};

/// Base class for top-down BVH builders.
class TopDownBuilder {
public:
    /// Threshold (number of primitives) under which the builder
    /// doesn't spawn any more OpenMP tasks.
    size_t task_spawn_threshold = 1024;

    /// Maximum depth of the generated tree. This can be used to make
    /// sure the required traversal stack size is under a given constant.
    size_t max_depth = 64;

    /// Largest permissible leaf size. The builder will attempt to split
    /// using a median split on the largest axis as a default strategy
    /// to avoid creating leaves that are larger than this threshold.
    size_t max_leaf_size = 16;

protected:
    ~TopDownBuilder() {}

    // task.build(work_item) 内部不适合做并发，但按道理可以一次性产生很多 task，对所有task 做并发，
    //而不应该写成递归形式，递归则单向串行，很难做好的并发处理
    template <typename BuildTask, typename... Args>
    void run_task(BuildTask& task, Args&&... args) {
        using WorkItem = typename BuildTask::WorkItemType;
        std::stack<WorkItem> stack;
        stack.emplace(std::forward<Args&&>(args)...);
        //int stackCnt = 0;
        while (!stack.empty()) {
            //stackCnt++; //串行执行了2000次 task.build(work_item)，每次 task.build(work_item)执行完成所需时间都极短，task.build(work_item)内部所以无需并发，否则反而会耽误速度
            //std::cout<<"stackCnt== "<< stackCnt<<std::endl;
            auto work_item = stack.top();
            assert(work_item.depth <= max_depth);
            stack.pop();

            auto more_work = task.build(work_item);
            if (more_work) {
                if (more_work->first.work_size() > more_work->second.work_size())
                    std::swap(more_work->first, more_work->second);

                stack.push(more_work->second);
                auto first_item = more_work->first;
                if (first_item.work_size() > task_spawn_threshold) {
                    BuildTask new_task(task);
//#ifdef _OPENMPMY
                   // #pragma omp  task firstprivate(new_task, first_item)
                 //   run_task(new_task, first_item);
//#endif
                    //#pragma omp parallel num_threads(1)

                        #pragma omp parallel sections num_threads(5) firstprivate(new_task, first_item)
                        {
                            #pragma omp  section
                            {
                                std::cout<<"run_task(BuildTask omp_get_thread_num == "<<omp_get_thread_num() <<std::endl;

                                run_task(new_task, first_item);
                            }
                        }


                } else {
                    stack.push(first_item);
                }
            }
        }
    }
};

} // namespace bvh

#endif
