#!/usr/bin/env bash
# Runs the algorithm chosen in scripts/signal_controller.py ("CHOOSE THE ALGORITHM HERE")
# for the AM and PM levels below, for every seed. Same seeds and levels as the baseline sweep.
# Skips runs that already finished, so you can stop it and start it again.
#
# Usage:   ./run_sweep_controller.sh <folder name>      e.g.  ./run_sweep_controller.sh max_pressure
#          (use the algorithm's name, plus _nomsg if USE_MESSAGES = False)
# Then:    python scripts/metrics.py results/raw/<folder name> --out results/<folder name>

NAME=${1:?give a folder name, e.g. ./run_sweep_controller.sh max_pressure}

SEEDS="1 2 3 4 5 6 7 8 9 10"
AM_LEVELS="75 80 90 100 105 115 125"
PM_LEVELS="75 80 90 100 105 115 125"

run_one () {            # usage: run_one AM 90 3
  period=$1; level=$2; seed=$3
  out="results/raw/${NAME}/${period}_${level}_seed${seed}"
  if [ -f "$out/run_info.json" ]; then
    echo "skip  ${NAME} ${period}_${level} seed ${seed} (already done)"
    return
  fi
  echo "run   ${NAME} ${period}_${level} seed ${seed}"
  python scripts/signal_controller.py \
    --routes "la_routes/${period}_${level}.rou.xml" \
    --seed "$seed" \
    --out "$out"
}

for level in $AM_LEVELS; do
  for seed in $SEEDS; do run_one AM "$level" "$seed"; done
done

for level in $PM_LEVELS; do
  for seed in $SEEDS; do run_one PM "$level" "$seed"; done
done

echo "all done: python scripts/metrics.py results/raw/${NAME} --out results/${NAME}"