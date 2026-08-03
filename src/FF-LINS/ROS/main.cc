/*
 * FF-LINS: A Consistent Frame-to-Frame Solid-State-LiDAR-Inertial State Estimator 
 *
 * Copyright (C) 2023 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "fusion.h"

#include "ff_lins/common/logging.h"
#include "ff_lins/common/timecost.h"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#if __has_include(<tbb/global_control.h>)
#include <tbb/global_control.h>
#define FF_LINS_HAS_TBB_GLOBAL_CONTROL 1
#elif __has_include(<tbb/task_scheduler_init.h>)
#include <tbb/task_scheduler_init.h>
#define FF_LINS_HAS_TBB_TASK_SCHEDULER_INIT 1
#endif

void sigintHandler(int sig);
void checkStateThread(std::shared_ptr<Fusion> fusion);

int main(int argc, char *argv[]) {
    // Honor TBB_NUM_THREADS / OMP_NUM_THREADS for fair 1-thread eval. Without an
    // explicit cap, tbb::parallel_for under taskset -c N can stall for minutes.
    int tbb_threads = 0;
    if (const char *e = std::getenv("TBB_NUM_THREADS")) {
        try {
            tbb_threads = std::stoi(e);
        } catch (...) {
        }
    }
    if (tbb_threads <= 0) {
        if (const char *e = std::getenv("OMP_NUM_THREADS")) {
            try {
                tbb_threads = std::stoi(e);
            } catch (...) {
            }
        }
    }
#if defined(FF_LINS_HAS_TBB_GLOBAL_CONTROL)
    std::unique_ptr<tbb::global_control> tbb_ctl;
    if (tbb_threads > 0) {
        tbb_ctl = std::make_unique<tbb::global_control>(tbb::global_control::max_allowed_parallelism,
                                                        static_cast<size_t>(tbb_threads));
        std::cout << "TBB max_allowed_parallelism=" << tbb_threads << std::endl;
    }
#elif defined(FF_LINS_HAS_TBB_TASK_SCHEDULER_INIT)
    std::unique_ptr<tbb::task_scheduler_init> tbb_init;
    if (tbb_threads > 0) {
        tbb_init = std::make_unique<tbb::task_scheduler_init>(tbb_threads);
        std::cout << "TBB task_scheduler_init threads=" << tbb_threads << std::endl;
    }
#endif

    // Glog初始化
    Logging::initialization(argv, true, true);

    // ROS节点初始化
    ros::init(argc, argv, "ff_lins_node", ros::InitOption::NoSigintHandler);

    // 注册信号处理函数
    std::signal(SIGINT, sigintHandler);

    auto fusion = std::make_shared<Fusion>();

    // 退出检测线程
    std::thread check_thread(checkStateThread, fusion);

    std::cout << "Fusion process is started..." << std::endl;

    // 进入消息循环
    TimeCost timecost;
    fusion->run();
    check_thread.join();
    LOGI << "FF-LINS process costs " << timecost.costInSecond() << " seconds";

    // 关闭日志
    Logging::shutdownLogging();

    return 0;
}

void sigintHandler(int sig) {
    std::cout << "Terminate by Ctrl+C " << sig << std::endl;
    global_finished = true;
}

void checkStateThread(std::shared_ptr<Fusion> fusion) {
    std::cout << "Check thread is started..." << std::endl;

    auto fusion_ptr = std::move(fusion);
    while (!global_finished) {
        sleep(1);
    }

    // 退出LINS处理线程
    fusion_ptr->setFinished();
    std::cout << "FF-LINS has been shutdown ..." << std::endl;

    // 关闭ROS
    ros::shutdown();
    std::cout << "ROS node has been shutdown ..." << std::endl;
}
