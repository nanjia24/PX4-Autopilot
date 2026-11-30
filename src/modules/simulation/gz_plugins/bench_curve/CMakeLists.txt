add_library(fpv5_bench_curve SHARED bench_curve.cpp InitialArmPose.cpp)
target_link_libraries(fpv5_bench_curve PRIVATE ${GZ_SIM_TARGET} ${GZ_PLUGIN_TARGET} ${GZ_TRANSPORT_TARGET})
