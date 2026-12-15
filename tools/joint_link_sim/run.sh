#!/usr/bin/env bash
# Joint link simulation: builds the real node and display sources for the PC and
# runs them against the simulated STM32 (tools/esp_link_sim.py).
#   tools/joint_link_sim/run.sh            # 20 s, M4 with a JOINTS handler: the checks
#   tools/joint_link_sim/run.sh current    # 8 s, an M4 without the 0x30 handler: what it cost
# Needs Windows, LLVM clang++ and Python 3. Writes to tools/joint_link_sim/build/.
set -u
cd "$(dirname "$0")"
R=../..
CXX=${CXX:-"/c/Program Files/LLVM/bin/clang++.exe"}
PY=${PY:-python}
MODE=${1:-joints}
OUT=build
mkdir -p $OUT

F="-std=c++17 -O2 -Wall -Istubs -D_USE_MATH_DEFINES -D_CRT_SECURE_NO_WARNINGS"
N="-I$R/ESP32C3_JointNode/include -DSerial=g_node_serial"
D="-I$R/ESP32_Display_JointRx/include -I$R/ESP32_Display_JointRx/src -DJOINT_FORWARD_TO_STM32=1 -DSerial=g_disp_serial"
# the simulated node's MAC (sim_platform.cpp kNodeMac), pinned like the real one
D="$D -DJOINT_NODE_MAC={0x02,0x4A,0x00,0x00,0x00,0x02}"
# The files shared between boards must stay byte-identical.
for f in ESP32C3_CartReceiver/include ESP32_Display_JointRx/include Common/Inc; do
    cmp -s $R/ESP32C3_JointNode/include/joint_radio_proto.h $R/$f/joint_radio_proto.h \
        || { echo "FAIL: $f/joint_radio_proto.h differs from the node's copy"; exit 1; }
done
for f in src/joint_rx.cpp src/joint_rx.h include/esp_link_proto.h; do
    cmp -s $R/ESP32_Display_JointRx/$f $R/ESP32C3_CartReceiver/$f \
        || { echo "FAIL: ESP32C3_CartReceiver/$f differs from the display's copy"; exit 1; }
done
echo "shared files: all copies identical"
set -e
"$CXX" $F $N -Dsetup=node_setup -Dloop=node_loop -c $R/ESP32C3_JointNode/src/main.cpp -o $OUT/node_main.o
"$CXX" $F $N -c $R/ESP32C3_JointNode/src/as5047p.cpp -o $OUT/as5047p.o
"$CXX" $F $D -c $R/ESP32_Display_JointRx/src/joint_rx.cpp -o $OUT/joint_rx.o
"$CXX" $F $D -c $R/ESP32_Display_JointRx/src/uart_link.cpp -o $OUT/uart_link.o
"$CXX" $F -I$R/ESP32_Display_JointRx/include -c sim_platform.cpp -o $OUT/sim_platform.o
"$CXX" $OUT/node_main.o $OUT/as5047p.o $OUT/joint_rx.o $OUT/uart_link.o $OUT/sim_platform.o \
    -o $OUT/joint_link_sim.exe -lws2_32 -lwinmm

# The M4's frame 0x30 handler (CM4/Core/Src/joint_link.c), unit-tested on its own.
CC=${CC:-"$(dirname "$CXX")/clang.exe"}
"$CC" -std=c11 -O2 -Wall -Wextra -DJOINT_LINK_HOST_TEST -I$R/Common/Inc -I$R/CM4/Core/Inc \
    m4_joint_test.c $R/CM4/Core/Src/joint_link.c -o $OUT/m4_joint_test.exe
$OUT/m4_joint_test.exe
# The base receiver's UART parser (CM4 joint_uart_rx.c) into joint_link, through a wrapping DMA ring.
"$CC" -std=c11 -O2 -Wall -Wextra -DJOINT_LINK_HOST_TEST -DJOINT_UART_HOST_TEST -I$R/Common/Inc -I$R/CM4/Core/Inc \
    m4_joint_uart_test.c $R/CM4/Core/Src/joint_uart_rx.c $R/CM4/Core/Src/joint_link.c -o $OUT/m4_joint_uart_test.exe
$OUT/m4_joint_uart_test.exe
# The base receiver's own framing (ESP32C3_CartReceiver/src/uart_link.cpp) into that parser.
"$CC" -std=c11 -O2 -Wall -Wextra -DJOINT_LINK_HOST_TEST -DJOINT_UART_HOST_TEST -I$R/Common/Inc -I$R/CM4/Core/Inc \
    -c $R/CM4/Core/Src/joint_uart_rx.c -o $OUT/rx_joint_uart_rx.o
"$CC" -std=c11 -O2 -Wall -Wextra -DJOINT_LINK_HOST_TEST -I$R/Common/Inc -I$R/CM4/Core/Inc \
    -c $R/CM4/Core/Src/joint_link.c -o $OUT/rx_joint_link.o
"$CXX" -std=c++17 -O2 -Wall -Wextra -Istubs -I$R/ESP32C3_CartReceiver/include -I$R/ESP32C3_CartReceiver/src \
    -I$R/Common/Inc -I$R/CM4/Core/Inc -D_CRT_SECURE_NO_WARNINGS receiver_uart_test.cpp \
    $R/ESP32C3_CartReceiver/src/uart_link.cpp $OUT/rx_joint_uart_rx.o $OUT/rx_joint_link.o -o $OUT/receiver_uart_test.exe
$OUT/receiver_uart_test.exe
# The STM32 side end to end: real M4 handler into the real M7 estimator (CM7 joint_est.c).
"$CC" -std=c11 -O2 -Wall -Wextra -D_USE_MATH_DEFINES -DJOINT_LINK_HOST_TEST -DJOINT_EST_HOST_TEST \
    -I$R/Common/Inc -I$R/CM4/Core/Inc -I$R/CM7/Core/Inc m7_joint_est_test.c \
    $R/CM4/Core/Src/joint_link.c $R/CM7/Core/Src/joint_est.c -o $OUT/m7_joint_est_test.exe
$OUT/m7_joint_est_test.exe
# The same with the old Butterworth rate filter, for comparison.
"$CC" -std=c11 -O2 -Wall -Wextra -D_USE_MATH_DEFINES -DJOINT_LINK_HOST_TEST -DJOINT_EST_HOST_TEST \
    -DJOINT_EST_KF=0 -I$R/Common/Inc -I$R/CM4/Core/Inc -I$R/CM7/Core/Inc m7_joint_est_test.c \
    $R/CM4/Core/Src/joint_link.c $R/CM7/Core/Src/joint_est.c -o $OUT/m7_joint_est_butter.exe
$OUT/m7_joint_est_butter.exe
# The controlled cart stop (CM7 cart_brake.c) against a cart model.
"$CC" -std=c11 -O2 -Wall -Wextra -D_USE_MATH_DEFINES -I$R/CM7/Core/Inc m7_cart_brake_test.c \
    $R/CM7/Core/Src/cart_brake.c -o $OUT/m7_cart_brake_test.exe
$OUT/m7_cart_brake_test.exe
set +e

rm -f $OUT/display.json $OUT/stm32.json
if [ "$MODE" = current ]; then SECS=8; else SECS=20; fi
"$PY" ../esp_link_sim.py --m4 "$MODE" --port 5011 --seconds $((SECS + 30)) \
    --display-report $OUT/display.json --report $OUT/stm32.json > $OUT/stm32.log 2>&1 &
SIM=$!
sleep 1
$OUT/joint_link_sim.exe --seconds $SECS --port 5011 --report $OUT/display.json | tee $OUT/harness.log
H=${PIPESTATUS[0]}
wait $SIM
S=$?
cat $OUT/stm32.log
if [ "$MODE" = current ]; then exit 0; fi
echo "harness exit $H, simulated STM32 exit $S"
[ $H -eq 0 ] && [ $S -eq 0 ]
