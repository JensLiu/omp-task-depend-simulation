#cmake_minimum_required(VERSION 4.0)
project(omp_task_dependency_simulation)

set(CMAKE_CXX_STANDARD 20)

add_executable(omp_task_dependency_simulation main.cpp
        kmp-commons.h
        kmp-deps.h
        kmp-simulation.cpp
)
