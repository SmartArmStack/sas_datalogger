#!/bin/bash

cd /root/sas_datalogger_devel || exit 1
ls .
colcon build || exit 1
source install/setup.bash
colcon test
colcon test-result --verbose || exit 1

# The same tests with sanitizers, in a subshell so that the examples below use the normal build.
# - The installed libraries reserve memory without the sanitizer, and Eigen would release it with the sanitizer's
#   functions. EIGEN_MALLOC_ALREADY_ALIGNED makes both do the same.
# - Python itself has no sanitizer, so its tests need it loaded first, and can't look for leaks.
[ -e /usr/lib/$(gcc -dumpmachine)/libasan.so.8 ] && [ -e /usr/lib/$(gcc -dumpmachine)/libubsan.so.1 ] || { sudo apt-get update -qq && sudo apt-get install -y -qq --no-install-recommends libasan8 libubsan1; }
colcon build --build-base build_san --install-base install_san --cmake-args -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -O1 -g -DEIGEN_MALLOC_ALREADY_ALIGNED=1" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined" -DCMAKE_SHARED_LINKER_FLAGS="-fsanitize=address,undefined" || exit 1
( source install_san/setup.bash
  export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
  ASAN_OPTIONS=detect_leaks=1 colcon test --build-base build_san --install-base install_san --ctest-args -LE pytest
  LD_PRELOAD="$(gcc -print-file-name=libasan.so) $(gcc -print-file-name=libstdc++.so)" ASAN_OPTIONS=detect_leaks=0 colcon test --build-base build_san --install-base install_san --ctest-args -L pytest
  colcon test-result --test-result-base build_san --verbose | grep -E "Summary: [1-9][0-9]* tests, 0 errors, 0 failures" ) || exit 1

# Each example with its own logger, which saves a file when the time is over
for example in cpp python; do
  timeout --foreground -s INT $TIMEOUT ros2 launch sas_datalogger sas_datalogger_launch.py &
  logger=$!
  timeout -s INT $TIMEOUT ros2 launch sas_datalogger sas_datalogger_client_${example}_example_launch.py
  wait $logger
done
[ "$(ls *.mat | wc -l)" -eq 2 ] || { echo "Each of the two loggers should have saved a file."; exit 1; }
ros2 run sas_datalogger sas_datalogger_client_example_result_check.py || exit 1

# The window has to stay open until the time is over, which timeout reports as 124
sudo apt-get install -y xvfb
sudo /usr/bin/Xvfb :99 -screen 0 1280x1024x24 &
for i in {1..100}; do [ -e /tmp/.X11-unix/X99 ] && break; sleep 0.1; done
timeout --foreground -s INT $TIMEOUT ros2 launch sas_datalogger sas_datalogger_client_cpp_example_launch.py &
timeout -s INT $TIMEOUT ros2 launch sas_datalogger sas_datalogger_gui_launch.py
[ $? -eq 124 ] || { echo "The window did not stay open."; exit 1; }
