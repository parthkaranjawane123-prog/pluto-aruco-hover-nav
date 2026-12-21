#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$HERE/../..
N=${1:-6}
PY=${PY:-python3}
$PY $ROOT/control/elq_design.py --header $ROOT/control/firmware/src/elq_defaults.h ${ELQ_DESIGN_ARGS:-}
mkdir -p $HERE/build
gcc -std=c99 -O2 -Wall -Wextra -fPIC -shared -fsingle-precision-constant -DELQ_DEFAULTS_H='"elq_defaults.h"' -DELQ_TEST \
    -I$ROOT/control/firmware/src $ROOT/control/firmware/src/elq.c $HERE/elq_shim.c -o $HERE/build/libelq.so -lm
for i in $(seq 0 $((N-1))); do cp $HERE/build/libelq.so $HERE/build/libelq_$i.so; done
echo "built $N copies"
