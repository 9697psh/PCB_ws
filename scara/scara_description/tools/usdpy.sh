#!/bin/bash
# Isaac Sim 의 USD 라이브러리로 파이썬 스크립트 실행 (SimulationApp 없이)
L=/home/rokey/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311
export PYTHONPATH=$L:$PYTHONPATH LD_LIBRARY_PATH=$L/bin:$LD_LIBRARY_PATH
exec ~/isaacsim/kit/python/bin/python3 "$@"
